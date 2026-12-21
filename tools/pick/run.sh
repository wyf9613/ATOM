#!/bin/bash
# Run from repository root. Restrict the container to the trial workspace.
set -eu
mkdir -p tmp/pick
docker run --rm --network none -e PYTHONPATH=/work/lib -e MUJOCO_GL=egl -e LIBGL_ALWAYS_SOFTWARE=1 \
 -v "$PWD/tmp/pick:/work" -v "$PWD/tools/pick:/code:ro" -w /work atom-sim-offline:20261212 "$@"
