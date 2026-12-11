#!/bin/sh
# Downloads curated real 3D household assets into .objects/:
# - Google Scanned Objects (CC-BY 4.0, MuJoCo MJCF by kevinzakka/mujoco_scanned_objects, MIT)
# - RoboCasa Lightwheel DishRack037 (Apache-2.0, Livfour/robocasa-assets)
# Run once per checkout before running the kitchen / dish-rack demos or tests.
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
Room_Essentials_Salad_Plate_Turquoise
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

echo "Fetching RoboCasa Lightwheel DishRack037 (HTTP range extract)..."
rm -rf "$DEST/DishRack037"
python3 - "$DEST/DishRack037" <<'PY'
import io, os, sys, urllib.request, zipfile

URL = "https://huggingface.co/datasets/Livfour/robocasa-assets/resolve/main/lightwheel.zip"
PREFIX = "lightwheel/dish_rack/DishRack037/"
OUT = sys.argv[1]

class HTTPRangeFile(io.RawIOBase):
    def __init__(self, url):
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD")) as r:
            self.length = int(r.headers["Content-Length"])
            self.url = r.geturl()
        self.pos = 0
    def readable(self): return True
    def seekable(self): return True
    def tell(self): return self.pos
    def seek(self, off, whence=io.SEEK_SET):
        self.pos = off if whence == 0 else (self.pos + off if whence == 1 else self.length + off)
        return self.pos
    def read(self, n=-1):
        if n == 0 or self.pos >= self.length:
            return b""
        end = self.length - 1 if n is None or n < 0 else min(self.length - 1, self.pos + n - 1)
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={self.pos}-{end}"})
        with urllib.request.urlopen(req) as r:
            data = r.read()
        self.pos += len(data)
        return data
    def readinto(self, b):
        data = self.read(len(b))
        b[:len(data)] = data
        return len(data)

with zipfile.ZipFile(io.BufferedReader(HTTPRangeFile(URL), buffer_size=65536)) as zf:
    for name in zf.namelist():
        if name.startswith(PREFIX) and not name.endswith("/"):
            rel = name[len(PREFIX):]
            target = os.path.join(OUT, rel)
            os.makedirs(os.path.dirname(target), exist_ok=True)
            with zf.open(name) as src, open(target, "wb") as dst:
                dst.write(src.read())
PY

echo "Scanned objects and DishRack037 are ready in $DEST"
