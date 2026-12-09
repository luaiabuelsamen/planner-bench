# Descartes + TrajOpt for Cartesian tool paths: descartes_light's ladder-graph solver and the planner-bench driver
# (main.cpp), built ON TOP OF the TrajOpt image (planner-bench/trajopt:latest, scripts/build/build_trajopt.sh), which must
# exist. Build with scripts/build/build_descartes.sh.
#
# The TrajOpt image holds tesseract's and trajopt's shared libraries and CMake package files but no headers (its
# build stages are not kept). This build does not compile tesseract or trajopt again: the builder stage puts the
# headers of the SAME pinned sources next to the libraries (the commits are compared with /opt/trajopt/VERSIONS and
# the build stops if they differ), compiles descartes_light (core only: the ladder-graph solver; the Boost-graph
# solvers are not built) and the driver, and the final image is the TrajOpt image plus libdescartes_light.so and the
# driver. tesseract_planning is not built: the driver implements the Descartes -> TrajOpt recipe itself.
#
# Headers come from: tesseract and trajopt (copied from the source trees at the pinned tags; neither has generated
# headers), boost_plugin_loader and cereal (copied), OSQP (configured, built and installed to a scratch prefix with the
# TrajOpt image's options, for its generated osqp_configure.h; the scratch library is not used, the driver links the
# image's libosqp.so).
ARG BASE=planner-bench/trajopt:latest
FROM ${BASE} AS builder
ARG JOBS=3
ARG BOOST_PLUGIN_LOADER_TAG=0.4.3
ARG CEREAL_COMMIT=0dc2c916b01b357ca7b45047b231c45740aabfa2
ARG OSQP_TAG=v1.0.0
ARG TESSERACT_TAG=0.35.0
ARG TRAJOPT_TAG=0.35.0
ARG DESCARTES_TAG=0.4.9
ENV DEBIAN_FRONTEND=noninteractive
# the development packages of the TrajOpt image's `libs` stage (the CMake package files of tesseract look for them)
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates pkg-config \
      libeigen3-dev libboost-dev libboost-system-dev libboost-filesystem-dev libboost-program-options-dev \
      libboost-graph-dev libboost-stacktrace-dev libboost-thread-dev libconsole-bridge-dev libtinyxml2-dev \
      libyaml-cpp-dev libassimp-dev liboctomap-dev liborocos-kdl-dev libbullet-dev libbullet-extras-dev \
      libjsoncpp-dev \
    && rm -rf /var/lib/apt/lists/*
ENV PREFIX=/opt/trajopt
ENV CMAKE_ARGS="-DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/trajopt -DCMAKE_PREFIX_PATH=/opt/trajopt -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF"

# Headers for the libraries already in the image
RUN set -e; mkdir -p /src ${PREFIX}/include && cd /src \
    && git clone -q --depth 1 --branch ${BOOST_PLUGIN_LOADER_TAG} https://github.com/tesseract-robotics/boost_plugin_loader.git \
    && cp -r boost_plugin_loader/include/. ${PREFIX}/include/ \
    && mkdir cereal && cd cereal && git init -q && git fetch -q --depth 1 https://github.com/Levi-Armstrong/cereal.git ${CEREAL_COMMIT} \
    && git checkout -q FETCH_HEAD && cd .. && cp -r cereal/include/. ${PREFIX}/include/ \
    && git clone -q --depth 1 --branch ${OSQP_TAG} https://github.com/osqp/osqp.git \
    && cmake -S osqp -B b/osqp -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/src/osqp_prefix -DBUILD_SHARED_LIBS=ON \
         -DBUILD_TESTING=OFF -DOSQP_BUILD_DEMO_EXE=OFF -DOSQP_BUILD_STATIC_LIB=OFF \
    && cmake --build b/osqp --target install -j${JOBS} && cp -r /src/osqp_prefix/include/. ${PREFIX}/include/ \
    && git clone -q --depth 1 --branch ${TESSERACT_TAG} https://github.com/tesseract-robotics/tesseract.git \
    && git clone -q --depth 1 --branch ${TRAJOPT_TAG} https://github.com/tesseract-robotics/trajopt.git \
    && for r in tesseract trajopt; do \
         c=$(git -C $r rev-parse HEAD | cut -c1-7); \
         grep -q "^$r .*($c)" ${PREFIX}/VERSIONS || { echo "$r headers ($c) are not the commit the image's libraries were built from:"; cat ${PREFIX}/VERSIONS; exit 1; }; \
       done \
    && grep -q "^osqp ${OSQP_TAG}$" ${PREFIX}/VERSIONS && grep -q "^boost_plugin_loader ${BOOST_PLUGIN_LOADER_TAG}$" ${PREFIX}/VERSIONS \
    && grep -q "^cereal $(echo ${CEREAL_COMMIT} | cut -c1-7)$" ${PREFIX}/VERSIONS \
    && for d in $(find tesseract -type d -name include -not -path '*/test_suite/*' -not -path '*/fcl/*' -not -path '*/vhacd/*' \
                    -not -path '*/ikfast/*' -not -path '*/opw/*' -not -path '*/ur/*') \
                trajopt/trajopt_common/include trajopt/trajopt_sco/include trajopt/trajopt/include; do \
         cp -r $d/. ${PREFIX}/include/; \
       done \
    && cd / && rm -rf /src

# descartes_light: the core library (ladder-graph solver, samplers, edge evaluators)
# One change, to its build flags only: descartes_light passes the x86 option -mno-avx to every compiler, which GCC
# rejects on other architectures ("unrecognized command-line option"); the option is removed when not on x86_64.
RUN set -e; mkdir -p /src && cd /src \
    && git clone -q --depth 1 --branch ${DESCARTES_TAG} https://github.com/swri-robotics/descartes_light.git \
    && git -C descartes_light rev-parse HEAD > /tmp/descartes.commit \
    && if [ "$(uname -m)" != x86_64 ]; then sed -i '/-mno-avx/d' descartes_light/descartes_light/core/cmake/core-macros.cmake; fi \
    && cmake -S descartes_light/descartes_light -B b/descartes ${CMAKE_ARGS} -DDESCARTES_BUILD_BGL=OFF -DDESCARTES_ENABLE_TESTING=OFF \
    && cmake --build b/descartes --target install -j${JOBS} \
    && cd / && rm -rf /src \
    && { cat ${PREFIX}/VERSIONS; echo "descartes_light ${DESCARTES_TAG} ($(cut -c1-7 /tmp/descartes.commit))"; } > ${PREFIX}/DESCARTES_VERSIONS

# The driver
COPY CMakeLists.txt main.cpp /src/descartes_driver/
RUN set -e; cmake -S /src/descartes_driver -B /src/b ${CMAKE_ARGS} && cmake --build /src/b --target install -j${JOBS} && rm -rf /src \
    && strip --strip-unneeded ${PREFIX}/bin/descartes_driver ${PREFIX}/lib/libdescartes_light.so \
    && LD_LIBRARY_PATH=${PREFIX}/lib ldd ${PREFIX}/bin/descartes_driver | grep -i 'not found' && exit 1 || true

FROM ${BASE}
COPY --from=builder /opt/trajopt/lib/libdescartes_light.so /opt/trajopt/lib/libdescartes_light.so
COPY --from=builder /opt/trajopt/bin/descartes_driver /opt/trajopt/bin/descartes_driver
COPY --from=builder /opt/trajopt/DESCARTES_VERSIONS /opt/trajopt/DESCARTES_VERSIONS
# every other runtime library (libgomp for descartes_light's OpenMP, KDL, Bullet, ...) is already in the base image;
# the builder stage stops if the driver has an unresolved library there, and this checks the final image
RUN LD_LIBRARY_PATH=/opt/trajopt/lib ldd /opt/trajopt/bin/descartes_driver | grep -i 'not found' && exit 1 || true
ENV LD_LIBRARY_PATH=/opt/trajopt/lib
ENTRYPOINT ["/opt/trajopt/bin/descartes_driver"]
