#!/bin/sh
# Downloads the Seeed reBot B601-RS arm model (MJCF, URDF, meshes) into .rebot/.
# Source: https://github.com/Seeed-Projects/reBot-DevArm (CERN-OHL-W v2).
# Run once per checkout.
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/.rebot"
COMMIT=afdbca9

if [ -d "$DEST" ]; then
    echo "$DEST already exists"
    exit 0
fi

# Only the RS arm folder, not the whole 640 MB repository.
git clone --filter=blob:none --sparse --no-checkout \
    https://github.com/Seeed-Projects/reBot-DevArm.git "$DEST"
git -C "$DEST" sparse-checkout set Rebot_Arm_description/RS
git -C "$DEST" checkout -q "$COMMIT"
echo "reBot RS model in $DEST/Rebot_Arm_description/RS"
