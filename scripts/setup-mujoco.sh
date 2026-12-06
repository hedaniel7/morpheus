#!/bin/sh
# Puts MuJoCo 4.1.0 into .mujoco/lib, where .cargo/config.toml points the
# mujoco-rs build. Run it once per checkout before `cargo build`.
#
# macOS: links the framework of an installed MuJoCo.app. Install it with
#        `brew install --cask mujoco` and open the app once, so that macOS
#        allows other programs to load its library.
# Linux: downloads the official release from GitHub and checks its SHA-256.
#
# MUJOCO_FRAMEWORK can name another mujoco.framework on macOS.
set -eu

VERSION=4.1.0
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/.mujoco"
LIB="$DEST/lib"

case "$(uname -s)" in
Darwin)
    FRAMEWORK=${MUJOCO_FRAMEWORK:-/Applications/MuJoCo.app/Contents/Frameworks/mujoco.framework}
    DYLIB="$FRAMEWORK/Versions/A/libmujoco.$VERSION.dylib"
    if [ ! -f "$DYLIB" ]; then
        echo "error: $DYLIB not found." >&2
        echo "Install MuJoCo $VERSION with 'brew install --cask mujoco' or set MUJOCO_FRAMEWORK." >&2
        exit 1
    fi
    # A quarantined library loads only once the user approved it (flag 0x40).
    FLAGS=$(xattr -p com.apple.quarantine "$DYLIB" 2>/dev/null | cut -d';' -f1)
    if [ -n "$FLAGS" ] && [ $((0x$FLAGS & 0x40)) -eq 0 ]; then
        echo "warning: $FRAMEWORK is quarantined and not yet approved;" >&2
        echo "open MuJoCo.app once, or programs will fail to load it." >&2
    fi
    rm -rf "$LIB"
    mkdir -p "$LIB"
    # mujoco-rs links against lib/libmujoco.dylib. The library's install name
    # is @rpath/mujoco.framework/..., so the framework goes next to it and
    # the build adds lib/ as the rpath.
    ln -s "$DYLIB" "$LIB/libmujoco.dylib"
    ln -s "$FRAMEWORK" "$LIB/mujoco.framework"
    ;;
Linux)
    case "$(uname -m)" in
    x86_64) ARCH=x86_64 SHA256=37ccefc17bbd880239337c1a51622140b19287769130acb619ceccf921eae8a7 ;;
    aarch64 | arm64) ARCH=aarch64 SHA256=622b605b48805efc24ddc536d5e4bddcd555840290823f96e0ae5070c213b2af ;;
    *) echo "error: no MuJoCo $VERSION release for $(uname -m)" >&2; exit 1 ;;
    esac
    NAME="mujoco-$VERSION-linux-$ARCH.tar.gz"
    URL="https://github.com/google-deepmind/mujoco/releases/download/$VERSION/$NAME"
    TMP=$(mktemp -d)
    trap 'rm -rf "$TMP"' EXIT
    echo "Downloading $URL"
    curl -fL --retry 3 -o "$TMP/$NAME" "$URL"
    echo "$SHA256  $TMP/$NAME" | sha256sum -c -
    tar -xzf "$TMP/$NAME" -C "$TMP"
    rm -rf "$LIB"
    mkdir -p "$DEST"
    mv "$TMP/mujoco-$VERSION/lib" "$LIB"
    ;;
*)
    echo "error: unsupported system $(uname -s)" >&2
    exit 1
    ;;
esac

echo "MuJoCo $VERSION is ready in $LIB"
