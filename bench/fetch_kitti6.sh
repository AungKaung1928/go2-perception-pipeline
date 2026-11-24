#!/usr/bin/env bash
# fetch_kitti6.sh <dest_dir>: the 6 KITTI HDL-64E scans bundled in Patchwork++ (url-kaist/patchwork-plusplus,
# data/000000-000005.bin, ~2 MB each), pinned to one upstream commit and checked by sha256.
# The scans are KITTI data (CC BY-NC-SA 3.0, cvlibs.net/datasets/kitti): not stored in this repo.
set -euo pipefail
dest=${1:?usage: fetch_kitti6.sh <dest_dir>}
rev=3e6903a1d5537a4cc2ace897b0bbb98a92d6014c
mkdir -p "$dest"
while read -r sum name; do
  curl -sfL -o "$dest/$name" "https://raw.githubusercontent.com/url-kaist/patchwork-plusplus/$rev/data/$name"
  echo "$sum  $dest/$name" | sha256sum -c --quiet
done <<'SUMS'
bf272996d5b6d25cc5589e1089137cb20a98b63bd4823a7fea5631b359f6d68c 000000.bin
d937cb1bc1ce9ca4e03ccaf69b7537e175c625ecef631b6d668b96aee002faa8 000001.bin
35ff6de88522818c44984113a3cbf9663e36dae8ae5d0f13f3dfb3bd389d15f2 000002.bin
7325ce02b1270bee72f4e11bf933cef4747edbf7671c8bdddee93fdec30dee8f 000003.bin
7d056c5acfbdb56f6c8cc78afb4db6dd0619acb54dd7d4e9cdce7abc4ad6238f 000004.bin
40eb337a4dc11381be53cfcbd005423dc3ff78f657bf90cbe8ab5e56a7043436 000005.bin
SUMS
echo "6 scans in $dest, sha256 ok"
