Mac standalone UF850 replay. Run from repo root. Use a fresh directory and unique filename per experiment. The container returns nonzero on demo failure. Inspect execution.log and simulation.log before rendering. A replay of joint feedback is independent of MoveIt result validation.

```sh
take=tmp/film/take4
mkdir "$take"
docker run --rm --network none -v "$PWD/$take:/out" -v "$PWD/tools/film:/film:ro" atom-sim-offline:20261212 bash /film/run.sh
# Mac venv tmp/film_env has numpy pillow imageio-ffmpeg
clang -O3 -shared tools/film/raster.c -o tmp/film/raster.dylib
tmp/film_env/bin/python tools/film/render.py "$take" output/video/take4.mp4
```

Fixed camera for the default six-joint demo only. Inspect framing for other paths. Time uses message stamps, duplicate stamps keep the last reading. Offline projection uses default UF850 joint frames, visual meshes and illustrative colors. No contacts or scene geometry reconstructed.
