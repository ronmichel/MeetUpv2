#!/usr/bin/env bash
# Download a single verified snapshot, or restore a previous random-run artifact.
set -euo pipefail
dir="$1"
mkdir -p "$dir"
cd "$dir"
base=https://download.geofabrik.de/europe/germany/bayern/oberbayern
curl -fLSs --retry 3 "$base/oberbayern-latest.osm.pbf" -o oberbayern-latest.osm.pbf
curl -fLSs --retry 3 "$base/oberbayern-latest.osm.pbf.md5" -o checksum.md5
printf '%s  oberbayern-latest.osm.pbf\n' "$(awk '{print $1;exit}' checksum.md5)" | md5sum -c -
curl -fLSs --retry 3 "$base/oberbayern.poly" -o oberbayern.poly
sha256sum oberbayern-latest.osm.pbf oberbayern.poly > SHA256SUMS
