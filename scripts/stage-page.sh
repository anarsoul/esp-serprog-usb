#!/usr/bin/env bash
# Put together the web installer: the page from docs/ and a release for it to
# install. The release goes under its tag, and under latest/ for when the page
# can't get the list of releases from GitHub.
#
#   scripts/stage-page.sh <tag> <image> <licenses> <out dir>
#
# To try it locally: python3 -m http.server -d <out dir>, then open
# http://localhost:8000/ (Web Serial needs HTTPS or localhost).
set -euo pipefail
tag="$1" image="$2" licenses="$3" out="$4"

mkdir -p "$out"
cp "$(dirname "$0")/../docs/index.html" "$out/"
cp "$licenses" "$out/licenses.txt"
for dir in "$tag" latest; do
  mkdir -p "$out/$dir"
  cp "$image" "$out/$dir/esp-serprog.bin"
  cat > "$out/$dir/manifest.json" <<EOF
{
  "name": "esp-serprog",
  "version": "${tag#v}",
  "new_install_prompt_erase": false,
  "new_install_improv_wait_time": 0,
  "builds": [
    {
      "chipFamily": "ESP32-C3",
      "parts": [{ "path": "esp-serprog.bin", "offset": 0 }]
    }
  ]
}
EOF
done
