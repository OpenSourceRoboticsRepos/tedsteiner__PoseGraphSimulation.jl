---
venue: ICRA
year: 2015
repo: tedsteiner__PoseGraphSimulation.jl
url: https://github.com/tedsteiner/PoseGraphSimulation.jl
commit: c2dd25b
paper: Location utility-based map reduction
languages: Julia (0.3)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/demo/run_demo.jl
base_image: ubuntu:14.04
gpu_required: "no"
data: synthetic (OpenStreetMap.jl simCityGrid 10x10 city) + downloaded MIT Tech Square OSM map from the OSM API (0.9 MB, at build time)
demo: simulate routes in street networks, generate iSAM pose graphs for full vs reduced anchor (loop-closure location) sets, solve with iSAM 1.7, report trajectory RMSE and error ratios vs the full map
run_command: docker build --progress=plain -t osrr/tedsteiner__posegraphsimulation.jl:demo . && docker run --rm --name osrr_psg osrr/tedsteiner__posegraphsimulation.jl:demo
result: partial
result_detail: "2 maps x 5 trials x 4 anchor sets = 40 iSAM graphs solved; mean RMSE grid none/rand25/rand50/full = 56.6/25.2/20.4/11.3 m, Tech Square 11.4/5.1/3.6/3.6 m; RESULT: PASS"
fixes: Julia 0.3.12 binary + archived METADATA.jl (git:// -> https rewrite) with pinned OpenStreetMap 0.8.2/Graphs 0.6.0/Geodesy 0.0.1/Winston 0.11.13; keep apt lists + install gettext/libcairo2-dev/libpango1.0-dev so Cairo.jl BinDeps uses system libs; WINSTON_OUTPUT=none (Tk needs $DISPLAY); build iSAM 1.7 from source; upstream isam() wrapper passes "-W file" as one argv entry -> call iSAM directly; OpenStreetMap.jl test map tech_square.osm Dropbox link dead -> re-fetch same bbox from OSM API
image_size: 821 MB
build_minutes: 10
work_minutes: 45
date: "2026-12-06"
---

## Summary

PoseGraphSimulation.jl is the simulation code behind the ICRA 2015 paper (Steiner, Huang, Leonard). It routes a vehicle through an OpenStreetMap street network, generates truth poses, odometry and loop-closure factors that are possible only at "anchor" (map database) locations, writes iSAM-format pose-graph files (one per anchor set), runs the iSAM solver and computes trajectory error metrics. The utility-based map-reduction selection algorithm itself is not in the repo. Only the simulation and evaluation tooling is.

The 2015 Julia 0.3 stack was rebuilt in Docker (Ubuntu 14.04, Julia 0.3.12, packages from the archived METADATA.jl, iSAM 1.7 from source). A headless demo runs the paper's pipeline on a synthetic Manhattan grid city and on the real MIT Tech Square map. Each map gets 5 trials and 4 anchor sets: none, a random 25 %, a random 50 %, and all revisited intersections. The demo reports RMSE against truth and error ratios relative to the full map. It ends with `[demo] RESULT: PASS`. CPU only, about 14 s.

## Repository

- `src/` (~1270 lines of Julia 0.3, 9 files): types, routing (`getWaypoints`, `computeRoute`, `interpolateRoute!`), measurement generation (`getPoses2D`, `getPoseOdometry`, `getMeasurements`, `getLoopFactors`), `makePoseGraph`, iSAM I/O (`writeMeasurements`, `writeTruthFile`, `readiSAMOutput`), solver wrapper `isam()`, error metrics (`posegraphError` with Kabsch alignment, `errorRatio(s)`, `epsilonTrajectory`), and Winston plots.
- `REQUIRE`: julia 0.3, OpenStreetMap 0.7, Graphs, Geodesy, Winston. No tests, no examples, no data. Usage is documented only in the thesis (Sec. 5.2.1).

## Steps

1. Read the sources. The code is Julia 0.3 only (`abstract`/`type`, `Union(...)`, `(Int,Int)` tuple types, `beginswith`, `int()`), so I chose an era stack instead of porting it.
2. Checked availability. The Julia 0.3.12 tarball is still on julialang-s3. iSAM 1.7 is still at people.csail.mit.edu/kaess/isam. The archived METADATA.jl on GitHub still clones. git 1.9.1 on trusty can still reach GitHub over https.
3. Ran an exploratory container (ubuntu:14.04). `Pkg.init(); Pkg.add(...)` resolved OpenStreetMap 0.8.2 (uses Geodesy, which matches the `Geodesy.ENU` types in this code), Graphs 0.6.0, Geodesy 0.0.1 and Winston 0.11.13, plus 18 dependencies.
   - Cairo build: `failed process: Process(`sudo apt-get install gettext`...)`. Fix: preinstall `gettext libcairo2-dev libpango1.0-dev`.
   - `import Winston`: `TclError("error initializing Tk: no display name and no $DISPLAY environment variable")`. Fix: `ENV WINSTON_OUTPUT=none`.
4. iSAM 1.7 built cleanly with cmake, Eigen 3.2 and SuiteSparse 4.2 from trusty.
5. OpenStreetMap.jl's test map `tech_square.osm` links to a dead Dropbox URL. I re-downloaded the same bbox (-71.0939,42.3626,-71.0891,42.3659) from api.openstreetmap.org. That is current OSM data, 0.9 MB.
6. Wrote the demo `docker/demo/run_demo.jl`. Julia 0.3 syntax issues: filtered comprehensions (`[x for x in y if c]`) and `Dict(a=>b)` are not supported, so I used `filter` and explicit assignment.
7. Upstream bug in `isam()`: it pushes `"-W $fname_result"` as one argv element. iSAM receives a filename with a leading space: `Slam.save: Cannot open output file.` The demo calls `isam -B -q -P -W result graph` directly, with the same flags the wrapper uses.
8. `getPoseOdometry()` produces noise-free odometry; the covariance only sets the information values written to the file. The demo therefore adds Gaussian noise (sigma 0.1 m / 0.02 m / 0.005 rad per step). With a larger heading noise (0.02 rad), one grid trial's full-map solution diverged to RMSE 1242 m (an iSAM local minimum from the odometry initialisation), so I used the lower noise.
9. Docker build issues:
   - First, with `--no-install-recommends` plus `rm -rf /var/lib/apt/lists/*`, Cairo.jl's BinDeps fell back to building gettext and glib-2.34 from source, and the glib configure failed.
   - Root cause: BinDeps only uses its apt provider when apt-cache works. Keeping the apt lists fixed it, and Cairo built in 20 s.
   - The final build took about 9.5 min, about 4 min of it cloning METADATA (host load average 13-20 during the build, other replications in parallel). Image is 821 MB.

## Result

`docker run --rm --name osrr_psg osrr/tedsteiner__posegraphsimulation.jl:demo` (about 14 s, load average about 21 at the time):

```
[demo] ==== scenario: grid10x10 ====
[demo] network: 100 vertices, 360 edges
[demo] grid10x10 trial 1: route 9200 m, 922 poses, 18 revisited anchors | RMSE [m] none=62.03 rand25=30.95 (5 LC) rand50=24.48 (10 LC) full=22.63 (20 LC)
...
[demo] grid10x10 trial 5: route 7200 m, 722 poses, 21 revisited anchors | RMSE [m] none=80.62 rand25=38.28 (9 LC) rand50=36.78 (16 LC) full=5.00 (31 LC)
[demo] grid10x10 mean RMSE [m]: none=56.63 rand25=25.19 rand50=20.37 full=11.31
[demo] grid10x10 error ratio vs full map: none=5.66 rand25=1.97 rand50=1.54
[demo] grid10x10 check (all finite, full-map error < odometry-only error): OK
[demo] ==== scenario: tech_square ====
[demo] network: 313 vertices, 568 edges
[demo] tech_square trial 1: route 3732 m, 700 poses, 73 revisited anchors | RMSE [m] none=10.11 rand25=2.50 (29 LC) rand50=1.59 (59 LC) full=3.02 (120 LC)
...
[demo] tech_square mean RMSE [m]: none=11.38 rand25=5.05 rand50=3.57 full=3.63
[demo] tech_square error ratio vs full map: none=5.79 rand25=1.33 rand50=0.19
[demo] tech_square check (all finite, full-map error < odometry-only error): OK
[demo] output files in /tmp/pgs_demo: 90
[demo] RESULT: PASS
```

The qualitative behaviour the paper relies on is visible: removing loop-closure locations increases trajectory error, and part of the map can be removed at moderate cost. The same output was seen in earlier runs in the development container, with different Tech Square numbers (see the notes).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tedsteiner__PoseGraphSimulation.jl.git
cd tedsteiner__PoseGraphSimulation.jl
docker build --progress=plain -t osrr/tedsteiner__posegraphsimulation.jl:demo .
docker run --rm --name osrr_psg osrr/tedsteiner__posegraphsimulation.jl:demo
# keep the iSAM graph / truth / result files:
docker run --rm --name osrr_psg -v $PWD/out:/out osrr/tedsteiner__posegraphsimulation.jl:demo julia /opt/demo/run_demo.jl /out
```

Env knobs: `PGS_TRIALS` (default 5), `PGS_OSM` (OSM file), `ISAM_BIN`.

## Limitations / notes

- The paper's location-utility computation and map-reduction selection are not in this repository. The demo uses random anchor subsets as the reduced maps, so it cannot reproduce the paper's figures or numbers. It exercises the simulation and evaluation pipeline the paper used.
- The odometry noise model is the demo's choice, because upstream `getPoseOdometry` adds no noise. The loop-closure noise comes from upstream (`getAnchorPoseMeas2D`).
- The grid scenario is deterministic with `srand(2015)`. The Tech Square numbers vary between runs because interpolated node IDs come from `hash(ENU)` (object-address based in Julia 0.3), which changes Dict iteration order.
- The Tech Square OSM data is current, not the 2014 snapshot, and needs network access at build time. If the download fails the scenario is skipped and the grid scenario still runs.
- The Winston plotting functions (`plotPoseGraph`, etc.) were not exercised: they need a display (Tk/Gtk backend). The covariance outputs (`isam -C`, `readiSAMOutputCov`, `epsilonTrajectory`) need a modified iSAM, per the upstream comment, and were not exercised.
- The upstream `isam()` wrapper argv bug is documented in CLAUDE.md. It is worked around in the demo, and no upstream file was changed.
- Reviewer note (result changed from success to partial): the paper's contribution, location-utility computation and utility-based map reduction, is not in the repository. The demo replaces the reduced maps with random anchor subsets, so the paper's main claim (utility-based reduction keeps localization error close to the full map at a fraction of its size) was not checked. Only the simulation and evaluation pipeline was reproduced.
