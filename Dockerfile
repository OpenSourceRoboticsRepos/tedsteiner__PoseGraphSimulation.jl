# Replication image for PoseGraphSimulation.jl (Steiner, Huang, Leonard, ICRA 2015,
# "Location utility-based map reduction").
#
# Era stack: Ubuntu 14.04 + Julia 0.3.12 (REQUIRE: julia 0.3) with the old METADATA-based Pkg
# (OpenStreetMap 0.8.2, Graphs 0.6.0, Geodesy 0.0.1, Winston 0.11.13), plus the iSAM 1.7
# command-line pose-graph solver (people.csail.mit.edu/kaess/isam) built from source.
#
# Build:
#   docker build --progress=plain -t osrr/tedsteiner__posegraphsimulation.jl:demo .
# Run the headless demo (CPU only, ~30 s, prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_psg osrr/tedsteiner__posegraphsimulation.jl:demo
# Keep the generated iSAM graph/truth/result files:
#   docker run --rm --name osrr_psg -v $PWD/out:/out osrr/tedsteiner__posegraphsimulation.jl:demo julia /opt/demo/run_demo.jl /out
# Interactive Julia with the package loaded:
#   docker run --rm -it osrr/tedsteiner__posegraphsimulation.jl:demo julia
FROM ubuntu:14.04

ENV DEBIAN_FRONTEND=noninteractive
# The apt lists are deliberately NOT removed: Cairo.jl's BinDeps only uses its apt-get provider
# (finds the system cairo/pango/glib/gettext) when apt-cache works; otherwise it falls back to
# building gettext/glib from 2012 sources, which fails.
RUN apt-get update && apt-get install -y \
        ca-certificates curl git build-essential cmake \
        libeigen3-dev libsuitesparse-dev \
        gettext libcairo2-dev libpango1.0-dev tk8.5 tcl8.5 libexpat1 libxml2 unzip

# Julia 0.3.12 (official binary, still on julialang-s3)
RUN curl -fsSL https://julialang-s3.julialang.org/bin/linux/x64/0.3/julia-0.3.12-linux-x86_64.tar.gz \
        | tar xz -C /opt && ln -s /opt/julia-*/bin/julia /usr/local/bin/julia && julia -e 'versioninfo()'

# iSAM 1.7 command-line solver
RUN curl -fsSL https://people.csail.mit.edu/kaess/isam/isam_v1_7.tgz | tar xz -C /tmp \
    && mkdir -p /tmp/isam_v1_7/build && cd /tmp/isam_v1_7/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j3 \
    && mkdir -p /opt/isam/bin && cp ../bin/isam /opt/isam/bin/ && rm -rf /tmp/isam_v1_7
ENV ISAM_BIN=/opt/isam/bin/isam

# Julia 0.3 packages from the (archived) METADATA.jl. git:// is gone on GitHub -> rewrite to https.
# Winston would load the Tk backend and fail without $DISPLAY -> force output_surface=none.
ENV WINSTON_OUTPUT=none
RUN git config --global url."https://github.com/".insteadOf git://github.com/ \
    && julia -e 'Pkg.init(); \
                 Pkg.add("OpenStreetMap", v"0.8.2", v"0.8.3"); \
                 Pkg.add("Graphs", v"0.6.0", v"0.6.1"); \
                 Pkg.add("Geodesy", v"0.0.1", v"0.0.2"); \
                 Pkg.add("Winston", v"0.11.13", v"0.11.14"); \
                 Pkg.status()' \
    && julia -e 'import Winston, OpenStreetMap, Graphs, Geodesy; println("deps ok")'

# The package itself (installed as an unregistered package directory)
COPY REQUIRE /root/.julia/v0.3/PoseGraphSimulation/REQUIRE
COPY src /root/.julia/v0.3/PoseGraphSimulation/src
RUN julia -e 'using PoseGraphSimulation; println("PoseGraphSimulation loaded")'

# Real street map for the second demo scenario: same bbox as OpenStreetMap.jl's (now dead-linked)
# tech_square.osm test map, fetched from the OSM API (current data, ~0.9 MB). Optional: the demo
# skips this scenario if the download failed.
RUN mkdir -p /opt/data && (curl -fsSL -o /opt/data/tech_square.osm \
        'https://api.openstreetmap.org/api/0.6/map?bbox=-71.0939,42.3626,-71.0891,42.3659' \
        || rm -f /opt/data/tech_square.osm); ls -la /opt/data

COPY docker/demo /opt/demo
WORKDIR /opt/demo
CMD ["julia", "/opt/demo/run_demo.jl", "/tmp/pgs_demo"]
