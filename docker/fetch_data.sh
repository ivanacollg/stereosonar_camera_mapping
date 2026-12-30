#!/usr/bin/env bash
# Download the authors' public sample data and YOLO weights (about 206 MB) into <dir>/bags and <dir>/models.
set -euo pipefail
dir=${1:?usage: fetch_data.sh <dir>}
mkdir -p "$dir/bags" "$dir/models"
get() {
  curl -fsSL -C - -o "$dir/$2" "https://drive.usercontent.google.com/download?id=$1&export=download&confirm=t" || true
  echo "$3  $dir/$2" | sha256sum -c -
}
get 1aWxSOQl_thYPSV9T7eppyR4q2qcjAaCD bags/single_disk_example.bag 4c6995f030aa81c74b9daa48a66a6923e930a2735ce868a7fd0c7d7b4c06da42
get 1BVXIKlnDgVWPyTD112yLWeOWVpn90ZaV models/tank_disks.pt c2a4d43d4b27c0ebcc311a8f7c1d9efc62dc9d77129b456b4ca5bacb78394a29
get 1tnl_MEebCsyFzAVuQFFyV_P80z-0k7j3 bags/stereo_sample_marina.bag e9dc71f413431fdfc60d63263c90597681e571ac7b0c5452fa64480657be0d8a
get 171E_ckYEUt-dcugqLs1HOhTu6CsXFySd models/marina.pt 639b906ee5ec972fee6a82df13bd8c5ee2455f9209ff6260cfda88d820313acf
