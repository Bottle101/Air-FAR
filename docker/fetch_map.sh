#!/bin/bash
# Download one Unity environment of the Aerial Autonomy Development Environment from the authors'
# Google Drive folder and keep only the prior point-cloud map (map.ply) and preview image.
# The Unity binaries themselves (GPU renderer) are discarded.
# Usage: fetch_map.sh <env_name> <dest_dir>
set -e
declare -A IDS=(
  [factory]=1MEDelzKY3wgny8w-kmaQ1yvUK5ZeQQ0T
  [office_building_1]=1bccSEX62Umr1eykRyZrC8vQTH56AwDmd
  [office_building_2]=13z-TDQVOY98MvlWd4ze9CzMWcLA8fJt1
  [old_town]=1SD7W3BHXl3BnE3vwYnKX1nXxabsYp57Z
  [town]=17PFtbKW2hjt1P886l61yg4bDuNguYV3X
  [urban_city]=1NDNLDaQXzBa5WhKPcQkXxe1NWkv5RLjA
  [village]=1raBpTO5qBldXm7jVwdTPmc5Maw3PzeWk
)
name=$1; dest=${2:-/maps}
id=${IDS[$name]}
[ -z "$id" ] && { echo "unknown env $name (choose: ${!IDS[*]})"; exit 1; }
mkdir -p "$dest"; tmp=$(mktemp -d)
gdown -q "$id" -O "$tmp/$name.zip"
unzip -o -q "$tmp/$name.zip" "$name/map.ply" "$name/render.jpg" -d "$dest"
rm -rf "$tmp"
ls -la "$dest/$name"
