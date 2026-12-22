#!/usr/bin/env bash
# Make the list of licenses of the crates the firmware is built from. Needs
# cargo-about (`cargo install --locked --features cli cargo-about`).
#
#   scripts/licenses.sh <out>
set -euo pipefail
cd "$(dirname "$0")/.."
cargo about generate --locked --fail -o "$1" about.hbs
echo "$1: $(wc -c < "$1") bytes" >&2
