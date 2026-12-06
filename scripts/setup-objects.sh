#!/bin/sh
# Downloads a curated set of real 3D-scanned household objects (Google Scanned
# Objects, CC-BY 4.0, converted to MuJoCo MJCF by kevinzakka/mujoco_scanned_objects,
# MIT) into .objects/. Run once per checkout before running the scanned-object
# demos or tests.
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/.objects"

MODELS="
Room_Essentials_Mug_White_Yellow
Threshold_Porcelain_Coffee_Mug_All_Over_Bead_White
Cole_Hardware_Mug_Classic_Blue
Nescafe_Tasters_Choice_Instant_Coffee_Decaf_House_Blend_Light_7_oz
Ecoforms_Cup_B4_SAN
BIA_Porcelain_Ramekin_With_Glazed_Rim_35_45_oz_cup
Threshold_Tray_Rectangle_Porcelain
"

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

echo "Fetching curated Google Scanned Objects (MuJoCo format)..."
git clone --depth 1 --filter=blob:none --sparse \
    https://github.com/kevinzakka/mujoco_scanned_objects.git "$TMP/repo"

SPARSE_PATHS=""
for m in $MODELS; do
    SPARSE_PATHS="$SPARSE_PATHS models/$m"
done
# shellcheck disable=SC2086
git -C "$TMP/repo" sparse-checkout set $SPARSE_PATHS

mkdir -p "$DEST"
for m in $MODELS; do
    rm -rf "$DEST/$m"
    mv "$TMP/repo/models/$m" "$DEST/$m"
done

echo "Scanned objects are ready in $DEST"
