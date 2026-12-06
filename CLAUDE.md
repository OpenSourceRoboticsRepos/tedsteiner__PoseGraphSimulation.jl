# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

PoseGraphSimulation.jl (Ted Steiner, MIT, 2014-2015) generates simulated 2D pose-graph SLAM datasets
(Manhattan-world style, iSAM text format) for a vehicle driving along routes in a street network,
using OpenStreetMap.jl. It was used for the ICRA 2015 paper "Location utility-based map reduction"
(Steiner, Huang, Leonard) and the author's thesis (Sec. 5.2.1): loop closures are only possible at
"anchor" (database) locations, so one compares the trajectory error obtained with the full set of
locations against reduced maps (subsets of anchors). The utility-based selection algorithm itself is
**not** in this repo; only the simulation, iSAM I/O, solver wrapper, error metrics and plots are.

Julia 0.3 code (`abstract`, `type`, `Union(...)`, `(Int,Int)` tuple types, `beginswith`, `int()`),
it will not load on any Julia >= 0.4 without porting. No tests, no docs.

## Architecture (`src/`)

- `PoseGraphSimulation.jl` - module, exports, includes the files below. Imports Graphs, Winston, Geodesy, OpenStreetMap.
- `posegraph_types.jl` - `Pose2D`, `Meas2D`, `Inf2D`, `BetweenFactor` (EDGE2), `PriorFactor` (PRIOR2), `PosegraphData`, a Dijkstra visitor.
- `posegraph_routing.jl` - `getWaypoints` (random recursive waypoint selection), `computeRoute` (shortest/fastest via OpenStreetMap.jl), `interpolateRoute!` (adds nodes every d metres), `distanceFromStart`.
- `posegraph_meas.jl` - `getPoses2D` (truth poses from route), `getPoseOdometry` (note: noise-free relative poses; the covariance only sets the information), `getMeasurements` (odometry + loop closures at revisited anchor nodes, one set per anchor set, sharing the same noisy loop closures), `getLoopFactors`, `getPriorMeasurements`.
- `posegraph_gen.jl` - `makePoseGraph` overloads: build measurements and write one iSAM file per anchor set.
- `posegraph_io.jl` - `writeMeasurements`, `writeTruthFile` (FLAG / WAYPOINTS / ANCHOR / Pose2d_Node lines, see `src/file_format.txt`), `readiSAMOutput`, `readiSAMTruth`, `readiSAMOutputCov`.
- `posegraph_solve.jl` - `isam(path, graph; fname_result=...)` runs the iSAM CLI. **Bug:** it pushes `"-W $fname"` as a single argv element, so iSAM gets a filename with a leading space and fails ("Slam.save: Cannot open output file."). The demo calls iSAM directly instead.
- `posegraph_error.jl` - `posegraphError` (Kabsch alignment + position RMSE), `epsilonTrajectory`, `errorRatio(s)` (relative error of reduced maps vs full map, last column = full map).
- `posegraph_plot.jl` - Winston plots (`plotPoseGraph`, `plotEpsilons`, ...), need a display.

## Docker (replication)

```bash
docker build --progress=plain -t osrr/tedsteiner__posegraphsimulation.jl:demo .
docker run --rm --name osrr_psg osrr/tedsteiner__posegraphsimulation.jl:demo     # prints [demo] RESULT: PASS|FAIL
docker run --rm -v $PWD/out:/out osrr/tedsteiner__posegraphsimulation.jl:demo julia /opt/demo/run_demo.jl /out
```

- Image: Ubuntu 14.04, Julia 0.3.12 binary, packages from the archived METADATA.jl (git:// rewritten to https),
  pinned OpenStreetMap 0.8.2 / Graphs 0.6.0 / Geodesy 0.0.1 / Winston 0.11.13; Cairo needs `gettext`,
  `libcairo2-dev`, `libpango1.0-dev` preinstalled (BinDeps otherwise prompts for sudo apt-get).
  `WINSTON_OUTPUT=none` avoids the Tk backend failing without `$DISPLAY`.
- iSAM 1.7 built from people.csail.mit.edu/kaess/isam at `/opt/isam/bin/isam` (`ISAM_BIN`).
- Repo is installed by copying `REQUIRE` + `src/` to `/root/.julia/v0.3/PoseGraphSimulation`.
- `docker/demo/run_demo.jl`: for a synthetic 10x10 grid city (`simCityGrid`) and the real MIT Tech Square
  OSM map (downloaded from the OSM API at build time; skipped if absent), 5 trials each: random waypoints ->
  route -> 10 m (5 m) interpolated truth poses -> noisy odometry -> loop closures for anchor sets
  {none, random 25 %, random 50 %, all revisited intersections} -> iSAM batch solve -> RMSE vs truth and error
  ratios vs the full map. PASS if all RMSEs are finite and the full-map error is below the odometry-only error.
  Env: `PGS_TRIALS`, `PGS_OSM`, `ISAM_BIN`.
