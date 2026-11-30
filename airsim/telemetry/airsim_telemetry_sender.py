import airsim
import socket
import json
import time
import csv

# ============================================================
# CONFIGURATION
# ============================================================
AIRSIM_IP = "127.0.0.1"
AIRSIM_RPC_PORT = 41451
NS3_IP = "172.29.32.189"
NS3_PORT = 41451

VEHICLES = ["UAV0", "UAV1", "UAV2", "UAV3", "UAV4", "UAV5"]
UAV_TO_NS3_ID = {
    "UAV0": "Drone1", "UAV1": "Drone2", "UAV2": "Drone3",
    "UAV3": "Drone4", "UAV4": "Drone5", "UAV5": "Drone6"
}

SEND_HZ = 10
SEND_INTERVAL = 1.0 / SEND_HZ
LANDING_GRACE_SECONDS = 5.0

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

print("Connecting to AirSim...")
client = airsim.MultirotorClient(ip=AIRSIM_IP, port=AIRSIM_RPC_PORT)
client.confirmConnection()
print("Connected to AirSim")

available_vehicles = []
print("Checking AirSim vehicles...")
for name in VEHICLES:
    try:
        client.getMultirotorState(vehicle_name=name)
        available_vehicles.append(name)
        print(f"[OK] {name} available")
    except Exception as e:
        print(f"[ERROR] {name}: {e}")

if len(available_vehicles) != 6:
    sock.close()
    raise RuntimeError("Not all six UAVs are available. Check settings.json.")

print("All 6 UAVs are available.")

log_file = open("airsim-sent-telemetry.csv", "w", newline="", encoding="utf-8")
fieldnames = ["sequence", "uav_id", "vehicle_name", "timestamp",
              "x", "y", "z", "vx", "vy", "vz", "send_status"]
writer = csv.DictWriter(log_file, fieldnames=fieldnames)
writer.writeheader()
log_file.flush()

print(f"Sending telemetry to {NS3_IP}:{NS3_PORT}")
print(f"Update rate: {SEND_HZ} Hz per UAV")
print(f"Stop condition: all UAVs landed for {LANDING_GRACE_SECONDS} seconds.")
print("Press Ctrl+C to stop.")

sequence = 0
all_landed_since = None
stop_sent = False

try:
    while not stop_sent:
        loop_start = time.monotonic()
        landed_status = {}
        state_read_ok = True

        for vehicle_name in VEHICLES:
            try:
                state = client.getMultirotorState(vehicle_name=vehicle_name)
                kinematics = state.kinematics_estimated
                position = kinematics.position
                velocity = kinematics.linear_velocity
                timestamp = time.time()

                landed_status[vehicle_name] = (
                    state.landed_state == airsim.LandedState.Landed
                )

                packet = {
                    "sequence": sequence,
                    "uav_id": UAV_TO_NS3_ID[vehicle_name],
                    "timestamp": timestamp,
                    "x": float(position.x_val),
                    "y": float(position.y_val),
                    "z": float(position.z_val),
                    "vx": float(velocity.x_val),
                    "vy": float(velocity.y_val),
                    "vz": float(velocity.z_val)
                }
                payload = json.dumps(packet, separators=(",", ":"), allow_nan=False).encode("utf-8")
                sent_bytes = sock.sendto(payload, (NS3_IP, NS3_PORT))
                send_status = "SENT" if sent_bytes == len(payload) else "PARTIAL"

                writer.writerow({
                    "sequence": sequence, "uav_id": UAV_TO_NS3_ID[vehicle_name],
                    "vehicle_name": vehicle_name, "timestamp": timestamp,
                    "x": packet["x"], "y": packet["y"], "z": packet["z"],
                    "vx": packet["vx"], "vy": packet["vy"], "vz": packet["vz"],
                    "send_status": send_status
                })
                print(f"[TX] Seq={sequence} {vehicle_name}->{UAV_TO_NS3_ID[vehicle_name]} "
                      f"Pos=({packet['x']:.2f},{packet['y']:.2f},{packet['z']:.2f}) "
                      f"Landed={landed_status[vehicle_name]}")
                sequence += 1
            except Exception as e:
                state_read_ok = False
                landed_status[vehicle_name] = False
                print(f"[ERROR] Failed to read/send {vehicle_name}: {e}")

        log_file.flush()

        if state_read_ok and all(landed_status.get(v, False) for v in VEHICLES):
            if all_landed_since is None:
                all_landed_since = time.monotonic()
                print("[LANDING] All six UAVs detected landed; grace timer started.")
            elif time.monotonic() - all_landed_since >= LANDING_GRACE_SECONDS:
                stop_packet = json.dumps({"command": "STOP"}).encode("utf-8")
                sock.sendto(stop_packet, (NS3_IP, NS3_PORT))
                stop_sent = True
                print("[STOP] Five-second landing grace period complete. STOP sent to NS-3.")
        else:
            if all_landed_since is not None:
                print("[LANDING] Landing condition interrupted; grace timer reset.")
            all_landed_since = None

        elapsed = time.monotonic() - loop_start
        sleep_time = SEND_INTERVAL - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)

except KeyboardInterrupt:
    print("\\nStopping telemetry sender manually...")
finally:
    log_file.close()
    sock.close()
    print("Telemetry sender stopped.")
