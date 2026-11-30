"""AirSim live UAV swarm visualizer.

Links are drawn only between UAVs that are actually communicating:
  * With a LinkStateListener (UDP feed from NS-3) a link is shown only when
    NS-3 reports that pair as connected.
  * Without a feed (or when the feed goes stale) it falls back to a distance
    threshold with hysteresis, as a stand-in for radio range.

Look: one link colour (soft teal glow + bright cyan core), white UAV nodes,
white labels, thin single-colour trails. Only short-lived, non-persistent
primitives are used; simFlushPersistentMarkers() is never called.
"""
from __future__ import annotations

import json
import math
import re
import socket
import time
from collections import deque
from typing import Callable, Iterable

GLOW_COLOR = [0.00, 0.30, 0.42, 1.0]   # wide, dark teal under-line
CORE_COLOR = [0.45, 1.00, 1.00, 1.0]   # thin, bright cyan centre line
NODE_COLOR = [1.00, 1.00, 1.00, 1.0]
LABEL_COLOR = [1.00, 1.00, 1.00, 1.0]
TRAIL_COLOR = [0.30, 0.65, 0.78, 1.0]


class LinkStateListener:
    """Receives NS-3 link state over UDP (non-blocking, no threads).

    Expected datagram (JSON), sent whenever the link set changes or ~5 Hz:
        {"links": [["Drone1", "Drone2"], ["Drone2", "Drone3"]]}
    Names may be NS-3 ids ("Drone1" = UAV0) or AirSim names ("UAV0").
    Calling the object returns a set of frozenset({uavA, uavB}) or None if
    nothing has arrived within stale_after seconds.
    """

    def __init__(self, port: int, host: str = "0.0.0.0", stale_after: float = 2.0,
                 log: Callable[[str], None] = print):
        self.stale_after = float(stale_after)
        self.log = log
        self._links = None
        self._last_rx = None
        self._was_live = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, int(port)))
        self.sock.setblocking(False)
        self.log(f"[VIS] listening for NS-3 link state on UDP {host}:{port}")

    @staticmethod
    def _to_uav(name):
        name = str(name)
        m = re.fullmatch(r"(?i)drone\s*(\d+)", name)
        if m:
            return f"UAV{int(m.group(1)) - 1}"
        m = re.fullmatch(r"(?i)uav\s*(\d+)", name)
        if m:
            return f"UAV{int(m.group(1))}"
        return name

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
                links = set()
                for a, b in msg.get("links", []):
                    ua, ub = self._to_uav(a), self._to_uav(b)
                    if ua != ub:
                        links.add(frozenset((ua, ub)))
                self._links = links
                self._last_rx = time.monotonic()
            except Exception as exc:
                self.log(f"[VIS] bad link packet ignored: {exc}")

    def __call__(self):
        self.poll()
        live = (self._last_rx is not None
                and time.monotonic() - self._last_rx <= self.stale_after)
        if live != self._was_live:
            self.log("[VIS] NS-3 link feed " + ("live" if live else
                     "stale -> using distance fallback"))
            self._was_live = live
        return self._links if live else None

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


class SwarmVisualizer:
    def __init__(
        self,
        client,
        vehicle_names: Iterable[str],
        vector_factory: Callable[[float, float, float], object],
        *,
        topology_range: float = 15.0,
        refresh_period: float = 0.20,
        marker_lifetime: float | None = None,
        label_height: float = 3.0,
        label_scale: float = 4.0,
        point_size: float = 12.0,
        line_thickness: float = 3.0,
        trail_length: int = 20,
        trail_min_step: float = 0.5,
        trail_thickness: float = 2.0,
        hysteresis: float = 0.10,
        max_lifetime: float = 1.0,
        link_source: Callable[[], object] | None = None,
        label_prefix: str = "DRONE ",
        label_offset: int = 0,
        log: Callable[[str], None] = print,
    ):
        self.client = client
        self.vehicle_names = tuple(vehicle_names)
        self.vector_factory = vector_factory
        self.topology_range = float(topology_range)
        self.refresh_period = float(refresh_period)
        self.marker_lifetime = (
            float(marker_lifetime) if marker_lifetime is not None
            else 1.6 * self.refresh_period
        )
        self.label_height = float(label_height)
        self.label_scale = float(label_scale)
        self.point_size = float(point_size)
        self.line_thickness = float(line_thickness)
        self.trail_length = int(trail_length)
        self.trail_min_step = float(trail_min_step)
        self.trail_thickness = float(trail_thickness)
        self.hysteresis = max(0.0, float(hysteresis))
        self.max_lifetime = float(max_lifetime)
        self.link_source = link_source
        self.label_prefix = label_prefix
        self.label_offset = int(label_offset)
        self.log = log
        self._last_topology = None
        self._active_links = set()
        self._pose_source = {}
        self._last_update_t = None
        self._trails = {n: deque(maxlen=max(self.trail_length, 2))
                        for n in self.vehicle_names}

        if not self.vehicle_names:
            raise ValueError("vehicle_names cannot be empty")
        if len(set(self.vehicle_names)) != len(self.vehicle_names):
            raise ValueError("vehicle_names must be unique")
        for name, value in (
            ("topology_range", self.topology_range),
            ("refresh_period", self.refresh_period),
            ("label_height", self.label_height),
            ("label_scale", self.label_scale),
            ("point_size", self.point_size),
            ("line_thickness", self.line_thickness),
            ("trail_thickness", self.trail_thickness),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if (not math.isfinite(self.marker_lifetime)
                or self.marker_lifetime <= self.refresh_period):
            raise ValueError(
                "marker_lifetime must be finite and greater than refresh_period")
        mode = "NS-3 feed (distance fallback)" if link_source else "distance only"
        self.log(f"[VIS] links: {mode}, range={self.topology_range:.1f} m, "
                 f"refresh={self.refresh_period:.2f} s")

    # ------------------------------------------------------------------
    @staticmethod
    def _xyz(position):
        xyz = (float(position.x_val), float(position.y_val), float(position.z_val))
        if not all(math.isfinite(v) for v in xyz):
            raise ValueError("position contains NaN or infinity")
        return xyz

    def _read_positions(self):
        """Global-frame positions (the frame simPlot* draws in)."""
        positions, errors = {}, {}
        for vehicle in self.vehicle_names:
            try:
                p = None
                if self._pose_source.get(vehicle) != "vehicle":
                    pose = self.client.simGetObjectPose(vehicle)
                    try:
                        p = self._xyz(pose.position)
                        if self._pose_source.get(vehicle) is None:
                            self._pose_source[vehicle] = "object"
                    except ValueError:
                        p = None
                if p is None:
                    pose = self.client.simGetVehiclePose(vehicle_name=vehicle)
                    p = self._xyz(pose.position)
                    if self._pose_source.get(vehicle) != "vehicle":
                        self._pose_source[vehicle] = "vehicle"
                        self.log(f"[VIS] {vehicle}: object pose unavailable, "
                                 f"using vehicle pose (may be offset)")
                positions[vehicle] = p
            except Exception as exc:
                errors[vehicle] = str(exc)
        return positions, errors

    def _connected_pairs(self, positions):
        """Pairs that are communicating right now."""
        feed = None
        if self.link_source is not None:
            try:
                feed = self.link_source()
            except Exception as exc:
                self.log(f"[VIS] link source error: {exc}")
        vehicles = list(positions)
        pairs = []
        if feed is not None:
            for i, a in enumerate(vehicles):
                for b in vehicles[i + 1:]:
                    if frozenset((a, b)) in feed:
                        pairs.append((a, b))
            self._active_links = set(pairs)
            return pairs
        drop = self.topology_range * (1.0 + self.hysteresis)
        for i, a in enumerate(vehicles):
            for b in vehicles[i + 1:]:
                d = math.dist(positions[a], positions[b])
                limit = drop if (a, b) in self._active_links else self.topology_range
                if d <= limit:
                    pairs.append((a, b))
        self._active_links = set(pairs)
        return pairs

    def _update_trails(self, positions):
        for vehicle, p in positions.items():
            trail = self._trails[vehicle]
            if not trail or math.dist(trail[-1], p) >= self.trail_min_step:
                trail.append(p)

    # ------------------------------------------------------------------
    def update(self):
        """Read fresh poses and draw one frame; return testable stats."""
        if self.client is None:
            return {"positions": 0, "edges": 0, "errors": {"client": "not connected"}}

        positions, errors = self._read_positions()
        if not positions:
            if errors:
                self.log(f"[VIS] No UAV poses available: {errors}")
            return {"positions": 0, "edges": 0, "errors": errors}

        draw_errors = {}
        vf = self.vector_factory
        now = time.monotonic()
        gap = (now - self._last_update_t) if self._last_update_t else self.refresh_period
        self._last_update_t = now
        life = min(max(self.marker_lifetime, 1.3 * gap), self.max_lifetime)

        # Nodes + labels
        labels, label_positions = [], []
        for vehicle, (x, y, z) in positions.items():
            n = self.vehicle_names.index(vehicle) + self.label_offset
            labels.append(f"{self.label_prefix}{n}")
            label_positions.append(vf(x, y, z - self.label_height))
        try:
            self.client.simPlotPoints([vf(*p) for p in positions.values()],
                                      color_rgba=NODE_COLOR, size=self.point_size,
                                      duration=life, is_persistent=False)
        except Exception as exc:
            draw_errors["points"] = str(exc)
        try:
            self.client.simPlotStrings(labels, label_positions,
                                       scale=self.label_scale,
                                       color_rgba=LABEL_COLOR, duration=life)
        except Exception as exc:
            draw_errors["labels"] = str(exc)

        # Links: only communicating pairs; 2 calls total (glow + core)
        pairs = self._connected_pairs(positions)
        topology = tuple(pairs)
        if topology != self._last_topology:
            self.log(f"[VIS] Communicating links: "
                     f"{topology if topology else 'none'}")
            self._last_topology = topology
        if pairs:
            pts = []
            for a, b in pairs:
                pts.append(vf(*positions[a]))
                pts.append(vf(*positions[b]))
            for color, thick, key in (
                (GLOW_COLOR, self.line_thickness * 3.0, "link_glow"),
                (CORE_COLOR, self.line_thickness, "link_core"),
            ):
                try:
                    self.client.simPlotLineList(pts, color_rgba=color,
                                                thickness=thick, duration=life,
                                                is_persistent=False)
                except Exception as exc:
                    draw_errors[key] = str(exc)

        # Trails
        if self.trail_length > 1:
            self._update_trails(positions)
            for vehicle in positions:
                trail = self._trails[vehicle]
                if len(trail) < 2:
                    continue
                try:
                    self.client.simPlotLineStrip([vf(*p) for p in trail],
                                                 color_rgba=TRAIL_COLOR,
                                                 thickness=self.trail_thickness,
                                                 duration=life, is_persistent=False)
                except Exception as exc:
                    draw_errors["trails"] = str(exc)

        if draw_errors:
            self.log(f"[VIS] Draw warnings: {draw_errors}")

        return {
            "positions": len(positions),
            "edges": len(pairs),
            "topology": topology,
            "errors": errors,
            "draw_errors": draw_errors,
            "positions_by_vehicle": positions,
        }
