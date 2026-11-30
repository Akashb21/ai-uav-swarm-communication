#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="/home/tech_ece/uav-swarm-project"
NS3_DIR="/home/tech_ece/ns-3-dev"

SOURCE_FILE="$PROJECT_DIR/scratch/uav-swarm/uav-phase2.cc"
BRIDGE_HEADER="$PROJECT_DIR/scratch/uav-swarm/airsim-udp-bridge.h"
BRIDGE_SOURCE="$PROJECT_DIR/scratch/uav-swarm/airsim-udp-bridge.cc"

RESULT_DIR="$PROJECT_DIR/results/phase2-test"

UAVS=6
SIM_TIME=180

AIRSIM_BRIDGE_HOST="${AIRSIM_BRIDGE_HOST:-0.0.0.0}"
AIRSIM_BRIDGE_PORT="${AIRSIM_BRIDGE_PORT:-41451}"
AIRSIM_UPDATE_MS="${AIRSIM_UPDATE_MS:-50}"
AIRSIM_STALE_TIMEOUT="${AIRSIM_STALE_TIMEOUT:-1.0}"
AIRSIM_INIT_TIMEOUT="${AIRSIM_INIT_TIMEOUT:-45.0}"

mkdir -p "$RESULT_DIR"

if [ ! -f "$NS3_DIR/ns3" ]; then
    echo "[ERROR] NS-3 executable not found: $NS3_DIR/ns3"
    exit 1
fi

for FILE in "$SOURCE_FILE" "$BRIDGE_HEADER" "$BRIDGE_SOURCE"; do
    if [ ! -f "$FILE" ]; then
        echo "[ERROR] Missing file: $FILE"
        exit 1
    fi
done

echo "=============================================="
echo "       UAV SWARM - PHASE 2"
echo "       AIRSIM LIVE TELEMETRY"
echo "=============================================="
echo "Project       : $PROJECT_DIR"
echo "NS-3 Build    : $NS3_DIR"
echo "UAVs          : $UAVS"
echo "Simulation    : $SIM_TIME seconds"
echo "AirSim UDP    : $AIRSIM_BRIDGE_HOST:$AIRSIM_BRIDGE_PORT"
echo "Results       : $RESULT_DIR"
echo "=============================================="

echo ""
echo "[1/3] Preparing NS-3 source..."

mkdir -p "$NS3_DIR/scratch/uav-swarm"

cp "$SOURCE_FILE" "$BRIDGE_HEADER" "$BRIDGE_SOURCE" \
   "$NS3_DIR/scratch/uav-swarm/"

echo ""
echo "[2/3] Building NS-3..."

cd "$NS3_DIR"
./ns3 build

echo ""
echo "[3/3] Starting AirSim-connected simulation..."

echo ""
echo "IMPORTANT:"
echo "Start AirSim with Drone1..Drone6."
echo "Start your Windows AirSim telemetry sender when NS-3 is waiting."
echo ""

./ns3 run "scratch/uav-swarm/uav-phase2 \
--nUavs=$UAVS \
--simTime=$SIM_TIME \
--useAirSim=true \
--airSimBindAddress=$AIRSIM_BRIDGE_HOST \
--airSimPort=$AIRSIM_BRIDGE_PORT \
--airSimUpdateMs=$AIRSIM_UPDATE_MS \
--airSimStaleTimeout=$AIRSIM_STALE_TIMEOUT \
--airSimInitTimeout=$AIRSIM_INIT_TIMEOUT \
--outputDir=$RESULT_DIR"

echo ""
echo "=============================================="
echo "SIMULATION FINISHED"
echo "=============================================="
echo "Updated results:"
ls -lh "$RESULT_DIR"
