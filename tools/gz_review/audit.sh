#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
[[ ${1:-} =~ ^[a-zA-Z0-9_-]+$ && -d "tmp/gz_review/$1/native" ]]
docker run --rm --network none -v "$PWD/tmp/gz_review/$1:/out" \
    -v "$PWD/tools/gz_review:/review:ro" -w /out atom-sim-offline:20261212 python3 /review/measure.py
