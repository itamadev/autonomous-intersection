#!/usr/bin/env bash
# Regenerate network.net.xml from the node/edge definitions.
#
# Run from the repository root:
#     ./sumo/build_network.sh
#
# --offset.disable-normalization keeps the junctions at the exact coordinates
# written in network.nod.xml. Without it netconvert shifts the whole network so
# its minimum corner sits at (0,0), which would move INT_01 to (50,50) and
# desynchronise SUMO from MockTopologyLoader and VehicleSpawner.
set -euo pipefail

cd "$(dirname "$0")/.."

NETCONVERT="${NETCONVERT:-.venv/bin/netconvert}"
if ! command -v "$NETCONVERT" >/dev/null 2>&1; then
    NETCONVERT="netconvert"
fi

"$NETCONVERT" \
    --node-files sumo/network.nod.xml \
    --edge-files sumo/network.edg.xml \
    --output-file sumo/network.net.xml \
    --offset.disable-normalization true \
    --no-turnarounds true \
    --junctions.corner-detail 5

echo "Wrote sumo/network.net.xml"
