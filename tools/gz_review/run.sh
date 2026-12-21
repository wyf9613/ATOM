#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
[[ ${1:-} =~ ^[a-zA-Z0-9_-]+$ ]] || { echo 'Supply a fresh run name'; exit 2; }
mkdir -p tmp/gz_review
out="$PWD/tmp/gz_review/$1"
mkdir "$out"
# Freeze the wrapper too. Bash can reread bytes in a bind mount mid-run.
mkdir "$out/scripts"
cp tools/gz_review/{setup_views.py,record.py,native.py,in_container.sh} "$out/scripts/"
cp tools/pick/refresh.py "$out/scripts/refresh.py"
docker run --rm --network none -v "$out:/out" -v "$out/scripts:/review:ro" \
  -v "$out/scripts/refresh.py:/refresh.py:ro" -w /out atom-sim-offline:20261212 bash /review/in_container.sh
