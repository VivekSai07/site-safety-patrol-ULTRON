#!/usr/bin/env bash
# Usage: run_bag.sh <bag_dir> [tmp_root] [out_root]   (bag_dir holds <name>_0.db3.zstd + metadata.yaml)
set -euo pipefail
BAG=$(realpath "$1"); NAME=$(basename "$BAG")
TMP=${2:-/mnt/OM/recon_tmp}/$NAME; OUT=${3:-/mnt/OM/recon_out}/$NAME
PY=${RECON_PY:-/mnt/OM/recon_venv/bin/python}; export PYTHONPATH=$(dirname "$0")/../src
mkdir -p "$TMP" "$OUT"
if [ ! -f "$OUT/ingest/ingest.json" ]; then
  cp "$BAG/metadata.yaml" "$TMP/"
  f=$(ls "$BAG"/*.zstd); b=$(basename "${f%.zstd}")
  zstd -d -q -f "$f" -o "$TMP/$b"
  sed -i -e "s/compression_format: zstd/compression_format: ''/" -e "s/compression_mode: FILE/compression_mode: ''/" -e "s/\.db3\.zstd/.db3/" "$TMP/metadata.yaml"
  $PY -m ultron.recon3d.ingest "$TMP" "$OUT/ingest" 10 | tee "$OUT/ingest.log"
  rm -f "$TMP"/*.db3
fi
[ -f "$OUT/poses_kiss.npy" ] || $PY -m ultron.recon3d.odom "$OUT/ingest" "$OUT" | tee "$OUT/odom.log"
[ -f "$OUT/room_poisson_mesh.ply" ] || $PY -m ultron.recon3d.lidar_map "$OUT/ingest" "$OUT" 0.03 | tee "$OUT/lidar_map.log"
if ls "$OUT/ingest/depth" >/dev/null 2>&1 && [ -n "$(ls -A "$OUT/ingest/depth")" ]; then
  [ -f "$OUT/room_tsdf_mesh.ply" ] || $PY -m ultron.recon3d.tsdf "$OUT/ingest" "$OUT" 0.0 | tee "$OUT/tsdf.log"
fi
echo done "$NAME"
