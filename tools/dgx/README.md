# EchoMap local and batch measurement generation

The H200 computes double-precision diffuse weights for all vehicle pairs and wall cells of a snapshot. Linux Node workers run the original specular solver, seeded Poisson and path sampling, visibility tests and observation model. The client fetches 12-snapshot blocks over a loopback SSH tunnel and orders them by snapshot before exposing the scenario to the existing estimators. The simulator starts the estimator once the complete scenario arrives. For eligible seeds 1–10 it reads existing physical paths first. On a miss those seeds can cache DGX-generated physical paths separately and apply the requested noise locally.

The remote requires a CUDA-capable Linux container, the CUDA toolkit and the headers and executable of Node 26.7 (the tested Mac/Linux version). Build in the project root using your actual Node header directory:

```sh
/usr/local/cuda/bin/nvcc -O3 -arch=sm_90 --fmad=false -shared -Xcompiler=-fPIC -Iinclude/node tools/dgx/weights.cu -o tools/dgx/weights.node
node tools/dgx/service.mjs
```

The service binds only to 127.0.0.1, defaults to port 18902 and six processes, and accepts normalized settings. From the Mac, forward a loopback port:

```sh
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:18901:127.0.0.1:18902 hanyang-dgx
```

The local compute server workers check `~/.config/echomap/dgx.json` for `{"url":"http://127.0.0.1:18901"}`. ECHOMAP_DGX_URL overrides this setting. An empty value uses the CPU. Public browser execution does not read this file. If the tunnel or service is unavailable the local worker retries the scenario on the CPU and records `cpu-fallback`. Set ECHOMAP_DGX_STRICT=1 in a measurement benchmark to propagate an error instead. Responses from the two machines need not have identical last bits.

For a server-side batch, put one simulator input object per line in settings.jsonl, then run on the DGX with the service running:

```sh
ECHOMAP_DGX_URL=http://127.0.0.1:18902 ECHOMAP_DGX_STRICT=1 node tools/dgx/batch.mjs < settings.jsonl > results.jsonl
```

To return only the two final wall estimates, run `node tools/dgx/batch.mjs --final-map < settings.jsonl`. It uses the same measurements and selected right-hand method as the simulator. Each line contains the final snapshot number and both maps. The normal sweep also computes per-snapshot metrics and diagnostics.

Use a run-specific directory on the allocated data volume for the input, output and stderr log. For repeatable timing on the Mac, `ECHOMAP_DGX_URL=http://127.0.0.1:18901 node tools/dgx/benchmark.mjs` compares fresh CPU generation and GPU requests including response transfer and decoding. The reported times exclude wall estimation and browser rendering.

GitHub Pages serves the H200-generated bank for the ten default roughness-2 seeds. On an eligible miss, its run and sweep workers request noise-independent physical paths from the dedicated HTTPS relay, then apply the original pose/range noise and run estimation in the browser. GPU availability and quotas do not change estimator settings. A cache hit can also reuse locally saved compatible paths. Other historical bank roughness presets retain their original measurements. To rebuild the GPU preset bank, set ECHOMAP_BUILD_DGX_URL to the private loopback endpoint and run node tools/build-truth-bank.mjs --roughness 2.

The relay accepts only bounded physical-measurement blocks and authorizes its single outbound DGX agent with a private secret; no public SSH, shell or local job-control endpoints. Public budget: two blocks in flight, twelve snapshots per block, two default full runs per client per ten minutes and twenty globally at ten vehicles. Quota units scale with pair count, with a minimum charge per request. Public live generation supports up to ten vehicles, roughness up to ten degrees, intensity up to fifteen and cell spacing at least 0.02 m. Zero scattering needs no GPU. Busy, offline and out-of-budget requests fall back to browser generation. Research batches on the loopback service do not use public quotas.

On container restart, restart the localhost CUDA service and then run node tools/dgx/public/agent.mjs with ECHOMAP_RELAY (the relay's wss /agent URL) and the private ECHOMAP_AGENT_KEY supplied from a protected file. Never put this key in a page, a URL or source control. The agent reconnects on a network interruption; it cannot run while the container is stopped.

## Optional H200 EchoSpline estimation for research batches

On the DGX, build the Node add-on with the same Node headers as the measurement module and run the parity check:

```sh
/usr/local/cuda/bin/nvcc -O3 --fmad=false -arch=sm_90 -shared -Xcompiler=-fPIC -Iinclude/node tools/dgx/stationary.cu -o tools/dgx/stationary.node
node tools/dgx/check-stationary.mjs
ECHOMAP_DGX_ESTIMATOR=h200 node tools/dgx/batch.mjs < settings.jsonl > results.jsonl
```

The flag selects the EchoSpline wall estimator independently of measurement generation. Each prefix uses only the observations received by that step. The H200 marks possible extrema of the two-leg path on the current spline grid in FP64. The JavaScript estimator checks those grid positions, matches ranges, fits the spline and tests upper/lower ambiguity using its usual rules. The batch result records the backend in `timing.echoSplineBackend`. The default is `cpu`; a requested H200 run reports a missing add-on or device as an error. Measure both options on the chosen fleet and run length because small prefixes incur transfer overhead.

## Archived unknown-start SLAM on H200

`archived-slam.py` reads measured JSONL records. Each record contains relative odometry `u[T,V,2]`, cumulative integer `offset[T*L+1]`, and a flat array of positive bistatic echo path lengths `echo[N]`, all distances in metres. It supports the archived 3- and 10-vehicle configurations. Each frame has `L=V*(V-1)/2` pairs, ordered (0,1), (0,2), …, (V−2,V−1). Offsets start at zero and end at N. The reader sorts the returns within each pair so the archived decoder receives the shortest path first. Supply positive measured `direct[T,L]` for the direct-plus-echo solver or omit it for echo-only operation. Each line is a self-contained prefix with one terminal estimate. The coordinate frame uses common heading axes and the first vehicle as the origin. Relative odometry is treated as exact.

Run this on the DGX using the private 11/25 `new-slam` archive. Keep its original sibling directories (`paired` or `echospline-flow-fleets-20261124`, and `cave-h200-mh-20261120`, including the archived solver's provenance sample). Python needs NumPy and CuPy for CUDA. Build `tools/dgx/stationary.node` as above. Node handles track association, common tangents and part of the spline fit on the CPU. The archived pose and wall updates and the distance-extrema scan use the H200. The archived `learned` arm also requires its private frozen `model.npz`.

```sh
python tools/dgx/archived-slam.py --archive "$SLAM_ARCHIVE" --arm pruned --node "$NODE_BIN" < measured.jsonl > maps.jsonl
```

Choose `full` for the original 17 hypotheses, `pruned` to retain four after the first 24 frames, or `learned` for the pruned solver and trained terminal wall decoder. Each solver supplies its inferred starts to EchoSpline. On the archived 501-column 0–100 m grid, both maps must support a column for the common-tangent fit to replace its height. Each output record gives `q` (inferred starting offsets), `lastPoses`, `x`, `wall` (unsupported columns are null), `updatedColumns`, `cudaCalls` and `status`. Prefixes too short to initialize return `insufficient-observations`. The range interval, slope model and odometry assumptions come from the archived experiment.
