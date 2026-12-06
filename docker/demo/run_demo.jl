# Headless demo for PoseGraphSimulation.jl (ICRA 2015, "Location utility-based map reduction").
# Pipeline as in the paper / thesis Sec. 5.2.1:
#   street network (OpenStreetMap.jl) -> random waypoints -> route -> interpolated truth poses
#   -> noisy odometry + loop closures at "anchor" (database) locations
#   -> iSAM pose-graph files for several anchor sets (full map vs. reduced maps)
#   -> solve each with the iSAM command-line tool -> trajectory RMSE vs. truth (Kabsch-aligned).
# Usage: julia run_demo.jl [outdir]
using PoseGraphSimulation
import OpenStreetMap
import Graphs
const PGS = PoseGraphSimulation

const ISAM = get(ENV, "ISAM_BIN", "/opt/isam/bin/isam")
const OUT  = length(ARGS) > 0 ? ARGS[1] : "/tmp/pgs_demo"
const TRIALS = int(get(ENV, "PGS_TRIALS", "5"))
mkpath(OUT)

# Odometry noise (std dev of forward/sideward/rotation) used to corrupt the true odometry.
# (getPoseOdometry() returns noise-free relative poses; the measurement noise is added here.)
const ODOM_SIGMA = [0.1, 0.02, 0.005]

function noisyOdometry(route, poses)
    odom_cov = inv(diagm([5.0,5.0,50.0]))   # same information as makePoseGraph()
    odom = getPoseOdometry(route, poses, odom_cov)
    for k = 2:length(odom)
        m = odom[k].meas
        n = ODOM_SIGMA .* randn(3)
        odom[k].meas = PGS.Meas2D(m.dx + n[1], m.dy + n[2], m.dT + n[3])
    end
    return odom
end

function runScenario(name, nodes, network, candidates; num_waypoints=12, min_dist=150.0, spacing=10.0)
    println("[demo] ==== scenario: $name ====")
    println("[demo] network: $(Graphs.num_vertices(network.g)) vertices, $(Graphs.num_edges(network.g)) edges")
    rmse = zeros(TRIALS, 4)   # columns: no anchors, random 25%, random 50%, all anchors
    nloops = zeros(Int, TRIALS, 4)
    labels = ["none", "rand25", "rand50", "full"]
    for trial = 1:TRIALS
        waypoints = getWaypoints(network, candidates, min_dist, num_waypoints)
        route, metric = computeRoute(network, waypoints, false)
        route_i = interpolateRoute!(nodes, route, spacing)
        poses = getPoses2D(nodes, route_i)

        # anchors = intersections that are revisited along the route (possible loop closures)
        counts = Dict{Int,Int}()
        for n in route; counts[n] = get(counts, n, 0) + 1; end
        revisited = filter(n -> counts[n] > 1, collect(keys(counts)))
        perm = revisited[randperm(length(revisited))]
        anchor_sets = Array{Int,1}[Int[-1], perm[1:div(length(perm),4)], perm[1:div(length(perm),2)], revisited]

        odom = noisyOdometry(route_i, poses)
        loop_cov = inv(diagm([50.0,50.0,100.0]))
        meas = getMeasurements(route_i, poses, anchor_sets, odom, loop_cov)

        flags = Dict{String,Any}()
        flags["MAP_NAME"] = name; flags["FASTEST"] = 0; flags["WAYPOINT_MIN_DIST"] = min_dist
        tname = joinpath(OUT, "$(name)_t$(trial)_truth.txt")
        writeTruthFile(tname, poses, waypoints=waypoints, anchors=anchor_sets[2:end],
                       flags=flags)
        for a = 1:4
            gname = joinpath(OUT, "$(name)_t$(trial)_$(labels[a]).txt")
            rname = joinpath(OUT, "$(name)_t$(trial)_$(labels[a])_result.txt")
            writeMeasurements(gname, meas[a])
            nloops[trial,a] = length(meas[a]) - length(odom)
            # NOTE: upstream isam() wrapper passes "-W $fname" as ONE argv entry (leading space in the
            # file name -> "Slam.save: Cannot open output file."), so iSAM is invoked directly here
            # with the same flags the wrapper would use (-B batch, -q quiet, -P Powell's dog-leg).
            run(`$ISAM -B -q -P -W $rname $gname` |> DevNull)
            est = readiSAMOutput(rname)
            truth = deepcopy(poses)
            @assert length(est) == length(truth)
            rmse[trial,a] = posegraphError(truth, est)
        end
        @printf("[demo] %s trial %d: route %.0f m, %d poses, %d revisited anchors | RMSE [m] none=%.2f rand25=%.2f (%d LC) rand50=%.2f (%d LC) full=%.2f (%d LC)\n",
                name, trial, metric, length(poses), length(revisited),
                rmse[trial,1], rmse[trial,2], nloops[trial,2], rmse[trial,3], nloops[trial,3], rmse[trial,4], nloops[trial,4])
    end
    m = mean(rmse, 1)
    # error ratio of each reduced map relative to the full map (cf. errorRatios() in the paper's code)
    ratios = errorRatio(rmse, TRIALS)
    @printf("[demo] %s mean RMSE [m]: none=%.2f rand25=%.2f rand50=%.2f full=%.2f\n", name, m[1], m[2], m[3], m[4])
    @printf("[demo] %s error ratio vs full map: none=%.2f rand25=%.2f rand50=%.2f\n", name, ratios[1], ratios[2], ratios[3])
    ok = all(isfinite(rmse)) && m[4] < m[1]
    println("[demo] $name check (all finite, full-map error < odometry-only error): ", ok ? "OK" : "FAIL")
    return ok
end

srand(2015)
oks = Bool[]

# 1) Synthetic Manhattan-world grid city (OpenStreetMap.simCityGrid), no data download needed
nodes, hwys, roads = OpenStreetMap.simCityGrid(fill(5, 10), fill(5, 10))
nodes = Dict{Int,OpenStreetMap.ENU}(nodes)
network = OpenStreetMap.createGraph(nodes, hwys, roads, Set(1:8))
push!(oks, runScenario("grid10x10", nodes, network, collect(keys(network.v)); min_dist=250.0))

# 2) Real OSM map: MIT Tech Square area (same bbox as OpenStreetMap.jl's test map), if available
osm = get(ENV, "PGS_OSM", "/opt/data/tech_square.osm")
if isfile(osm)
    n0, hw, bl, ft = OpenStreetMap.getOSMData(osm)
    bounds = OpenStreetMap.getBounds(OpenStreetMap.parseMapXML(osm))
    OpenStreetMap.cropMap!(n0, bounds, highways=hw, buildings=bl, features=ft, delete_nodes=true)
    nodesENU = OpenStreetMap.ENU(n0, OpenStreetMap.center(bounds))
    rw = OpenStreetMap.roadways(hw)
    net = OpenStreetMap.createGraph(nodesENU, hw, rw, Set(1:8))
    # candidate waypoints: intersections that belong to the routing network
    inters = OpenStreetMap.findIntersections(hw)
    cands = filter(i -> haskey(net.v, i), collect(keys(inters)))
    push!(oks, runScenario("tech_square", nodesENU, net, cands; num_waypoints=10, min_dist=100.0, spacing=5.0))
else
    println("[demo] OSM file $osm not found, skipping real-map scenario")
end

println("[demo] output files in $OUT: ", length(readdir(OUT)))
println("[demo] RESULT: ", all(oks) ? "PASS" : "FAIL")
exit(all(oks) ? 0 : 1)
