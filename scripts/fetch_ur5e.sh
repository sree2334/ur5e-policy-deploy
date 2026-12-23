#!/usr/bin/env bash
# Fetches the UR5e model from MuJoCo Menagerie (BSD-3-Clause) into sim/models/.
set -euo pipefail
dest="$(cd "$(dirname "$0")/.." && pwd)/sim/models"
if [ -f "$dest/universal_robots_ur5e/scene.xml" ]; then echo "already present: $dest"; exit 0; fi
tmp="$(mktemp -d)"
git clone -q --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie "$tmp"
git -C "$tmp" sparse-checkout set universal_robots_ur5e
mkdir -p "$dest" && cp -r "$tmp/universal_robots_ur5e" "$dest/"
rm -rf "$tmp"
echo "UR5e model in $dest/universal_robots_ur5e"
