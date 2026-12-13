#!/bin/sh
# Rebuild simulator.html after changing firmware code, then run every scenario.
# simulator.html itself needs nothing: just open it in a browser.
# Needs: brew install llvm wasi-libc wasi-runtimes, plus wasm-ld (brew install lld, or Rust).
set -e
cd "$(dirname "$0")/../.."
SOURCES="tools/simulator/sim.cpp src/control/balance.cpp src/vision/vision.cpp src/servo/servo.cpp"
FLAGS="-std=c++17 -O2 -Itest/stubs -Isrc/common -Isrc/vision -Isrc/control -Isrc/servo"
OUT=$(mktemp -d)

c++ $FLAGS $SOURCES -o "$OUT/check" && "$OUT/check" "$@"

BREW=$(brew --prefix)
LD=$(command -v wasm-ld || ls "$HOME"/.rustup/toolchains/stable-*/lib/rustlib/*/bin/gcc-ld/wasm-ld | head -1)
# Rust's copy of wasm-ld needs help finding its own LLVM library.
export DYLD_FALLBACK_LIBRARY_PATH="${LD%/lib/rustlib/*}/lib"
LIBC=$BREW/opt/wasi-libc/share/wasi-sysroot
LIBCXX=$BREW/opt/wasi-runtimes/share/wasi-sysroot
"$BREW/opt/llvm/bin/clang++" --target=wasm32-wasip1 --sysroot="$LIBC" -nostdinc++ \
    -isystem "$LIBCXX/include/wasm32-wasip1/c++/v1" -isystem "$LIBCXX/include/c++/v1" \
    -fno-exceptions -fno-rtti $FLAGS $SOURCES -nostdlib -fuse-ld="$LD" \
    -L"$LIBC/lib/wasm32-wasip1" -lc -Wl,--no-entry -Wl,--export-dynamic -Wl,--gc-sections -Wl,--strip-all -o "$OUT/sim.wasm"
python3 - "$OUT/sim.wasm" <<'PY'
import base64, pathlib, sys
here = pathlib.Path("tools/simulator")
wasm = base64.b64encode(pathlib.Path(sys.argv[1]).read_bytes()).decode()
(here / "simulator.html").write_text((here / "template.html").read_text().replace("@@WASM@@", wasm))
PY
rm -r "$OUT"
echo "Built tools/simulator/simulator.html"
