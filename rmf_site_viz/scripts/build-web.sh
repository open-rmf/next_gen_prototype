#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VIZ_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WEB_DIR="${VIZ_ROOT}/web"
MANIFEST="${VIZ_ROOT}/Cargo.toml"

# Run cargo from /tmp so an enclosing ROS colcon workspace .cargo/config.toml
# does not inject Jazzy/Lyrical crate patches into this standalone build.
(
    cd /tmp
    CARGO_PROFILE_RELEASE_LTO=true \
    CARGO_PROFILE_RELEASE_OPT_LEVEL=z \
    cargo build \
        --manifest-path "${MANIFEST}" \
        -p rmf_site_viz_web \
        --target wasm32-unknown-unknown \
        --release
)

WASM_IN="${VIZ_ROOT}/target/wasm32-unknown-unknown/release/rmf_site_viz_web.wasm"
RUST_BACKTRACE=1 wasm-bindgen --target web --out-dir "${WEB_DIR}" "${WASM_IN}"

if command -v wasm-opt >/dev/null 2>&1; then
    wasm-opt -Oz \
        -o "${WEB_DIR}/rmf_site_viz_web_bg_optimized.wasm" \
        "${WEB_DIR}/rmf_site_viz_web_bg.wasm"
else
    cp "${WEB_DIR}/rmf_site_viz_web_bg.wasm" \
        "${WEB_DIR}/rmf_site_viz_web_bg_optimized.wasm"
fi

echo "Built rmf_site_viz_web assets in ${WEB_DIR}"
