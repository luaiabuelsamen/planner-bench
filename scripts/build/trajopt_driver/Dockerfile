# TrajOpt (tesseract-robotics/trajopt: trajopt_common, trajopt_sco, trajopt) on Tesseract's core libraries, built from
# source, plus the planner-bench driver (main.cpp). Build with scripts/build/build_trajopt.sh.
#
# Only what TrajOpt needs is built: tesseract's core (common, geometry, scene_graph, state_solver, collision with
# Bullet, srdf, urdf, kinematics core + KDL, environment, visualization interfaces) and trajopt_common/sco/trajopt.
# Not built: FCL, VHACD, the collision test suite, IKFast/OPW/UR kinematics, Gazebo visualization, qpOASES,
# trajopt_ifopt, tesseract_planning, tests, examples, docs. The QP solver is OSQP.
#
# Two changes to tesseract, neither in code this benchmark runs:
#   1. tesseract_urdf's point-cloud loader (the only user of PCL, about 1 GB of packages) is not compiled: its lines
#      are removed from urdf/CMakeLists.txt, and one error message in urdf/src/octomap.cpp that names a constant from
#      the loader's header gets the constant's text (0.35.0 does not compile without the loader otherwise).
#   2. tesseract's example meshes (share/tesseract/support, 133 MB) are deleted after install.
# Every source is pinned to a tag or commit; the pins are written to /opt/trajopt/VERSIONS in the image.
FROM ros:humble-ros-base AS libs
ARG JOBS=3
ARG RICB_TAG=0.7.4
ARG BOOST_PLUGIN_LOADER_TAG=0.4.3
ARG CEREAL_COMMIT=0dc2c916b01b357ca7b45047b231c45740aabfa2
ARG OSQP_TAG=v1.0.0
ARG TESSERACT_TAG=0.35.0
ARG TRAJOPT_TAG=0.35.0
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates pkg-config \
      libeigen3-dev libboost-dev libboost-system-dev libboost-filesystem-dev libboost-program-options-dev \
      libboost-graph-dev libboost-stacktrace-dev libboost-thread-dev libconsole-bridge-dev libtinyxml2-dev \
      libyaml-cpp-dev libassimp-dev liboctomap-dev liborocos-kdl-dev libbullet-dev libbullet-extras-dev \
      libjsoncpp-dev \
    && rm -rf /var/lib/apt/lists/*
ENV PREFIX=/opt/trajopt
ENV CMAKE_ARGS="-DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/trajopt -DCMAKE_PREFIX_PATH=/opt/trajopt -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF"

# Small dependencies: the CMake helpers, the plugin loader, cereal (the fork tesseract names), OSQP 1.0
RUN set -e; mkdir -p /src && cd /src \
    && git clone -q --depth 1 --branch ${RICB_TAG} https://github.com/ros-industrial/ros_industrial_cmake_boilerplate.git \
    && cmake -S ros_industrial_cmake_boilerplate -B b/ricb ${CMAKE_ARGS} && cmake --build b/ricb --target install -j${JOBS} \
    && git clone -q --depth 1 --branch ${BOOST_PLUGIN_LOADER_TAG} https://github.com/tesseract-robotics/boost_plugin_loader.git \
    && cmake -S boost_plugin_loader -B b/bpl ${CMAKE_ARGS} && cmake --build b/bpl --target install -j${JOBS} \
    && mkdir cereal && cd cereal && git init -q && git fetch -q --depth 1 https://github.com/Levi-Armstrong/cereal.git ${CEREAL_COMMIT} \
    && git checkout -q FETCH_HEAD && cd .. \
    && cmake -S cereal -B b/cereal ${CMAKE_ARGS} -DJUST_INSTALL_CEREAL=ON && cmake --build b/cereal --target install -j${JOBS} \
    && git clone -q --depth 1 --branch ${OSQP_TAG} https://github.com/osqp/osqp.git \
    && cmake -S osqp -B b/osqp ${CMAKE_ARGS} -DOSQP_BUILD_DEMO_EXE=OFF -DOSQP_BUILD_STATIC_LIB=OFF \
    && cmake --build b/osqp --target install -j${JOBS} \
    && cd / && rm -rf /src

# Tesseract core
RUN set -e; mkdir -p /src && cd /src \
    && git clone -q --depth 1 --branch ${TESSERACT_TAG} https://github.com/tesseract-robotics/tesseract.git \
    && git -C tesseract rev-parse HEAD > /tmp/tesseract.commit \
    && sed -i -e '/find_package(PCL /d' -e '/src\/point_cloud.cpp/d' -e '/PCL_IO_LIBRARIES/d' -e '/PCL_INCLUDE_DIRS/d' \
              -e '/TESSERACT_PARSE_POINT_CLOUDS/d' tesseract/urdf/CMakeLists.txt \
    && sed -i 's/std::string(POINT_CLOUD_ELEMENT_NAME)/std::string("tesseract:point_cloud")/' tesseract/urdf/src/octomap.cpp \
    && cmake -S tesseract -B b/tesseract ${CMAKE_ARGS} -DTESSERACT_ENABLE_TESTING=OFF -DTESSERACT_ENABLE_EXAMPLES=OFF \
         -DTESSERACT_BUILD_FCL=OFF -DTESSERACT_BUILD_VHACD=OFF -DTESSERACT_BUILD_TEST_SUITE=OFF \
         -DTESSERACT_BUILD_IKFAST=OFF -DTESSERACT_BUILD_OPW=OFF -DTESSERACT_BUILD_UR=OFF \
         -DTESSERACT_BUILD_GZ_VISUALIZATION=OFF \
    && cmake --build b/tesseract --target install -j${JOBS} \
    && rm -rf ${PREFIX}/share/tesseract/support && cd / && rm -rf /src

# TrajOpt
RUN set -e; mkdir -p /src && cd /src \
    && git clone -q --depth 1 --branch ${TRAJOPT_TAG} https://github.com/tesseract-robotics/trajopt.git \
    && git -C trajopt rev-parse HEAD > /tmp/trajopt.commit \
    && for p in trajopt_common trajopt_sco trajopt; do \
         cmake -S trajopt/$p -B b/$p ${CMAKE_ARGS} -DTRAJOPT_ENABLE_TESTING=OFF -DTRAJOPT_BUILD_qpOASES=OFF \
         && cmake --build b/$p --target install -j${JOBS} || exit 1; \
       done \
    && cd / && rm -rf /src \
    && printf '%s\n' "trajopt ${TRAJOPT_TAG} ($(cut -c1-7 /tmp/trajopt.commit))" "tesseract ${TESSERACT_TAG} ($(cut -c1-7 /tmp/tesseract.commit))" \
         "osqp ${OSQP_TAG}" "boost_plugin_loader ${BOOST_PLUGIN_LOADER_TAG}" "ros_industrial_cmake_boilerplate ${RICB_TAG}" \
         "cereal $(echo ${CEREAL_COMMIT} | cut -c1-7)" "bullet $(dpkg-query -W -f='${Version}' libbullet-dev)" > ${PREFIX}/VERSIONS

# The driver
FROM libs AS builder
COPY CMakeLists.txt main.cpp /src/trajopt_driver/
RUN set -e; cmake -S /src/trajopt_driver -B /src/b ${CMAKE_ARGS} && cmake --build /src/b --target install -j${JOBS} && rm -rf /src \
    && find ${PREFIX}/lib ${PREFIX}/bin -type f \( -name '*.so*' -o -name trajopt_driver \) -exec strip --strip-unneeded {} + \
    && find ${PREFIX}/lib -name '*.a' -delete \
    && for f in $(LD_LIBRARY_PATH=${PREFIX}/lib ldd ${PREFIX}/bin/trajopt_driver ${PREFIX}/lib/*.so | awk '/=> \//{print $3}' | grep -v "^${PREFIX}" | sort -u); do \
         dpkg -S "$f" 2>/dev/null || dpkg -S "$(echo $f | sed 's#^/lib/#/usr/lib/#')" 2>/dev/null || dpkg -S "$(echo $f | sed 's#^/usr/lib/#/lib/#')" 2>/dev/null || echo "unowned: $f" >&2; \
       done | cut -d: -f1 | sort -u > ${PREFIX}/runtime-debs.txt && cat ${PREFIX}/runtime-debs.txt

FROM ros:humble-ros-base
COPY --from=builder /opt/trajopt/lib /opt/trajopt/lib
COPY --from=builder /opt/trajopt/bin/trajopt_driver /opt/trajopt/bin/trajopt_driver
COPY --from=builder /opt/trajopt/VERSIONS /opt/trajopt/runtime-debs.txt /opt/trajopt/
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends $(cat /opt/trajopt/runtime-debs.txt) \
    && rm -rf /var/lib/apt/lists/*
ENV LD_LIBRARY_PATH=/opt/trajopt/lib
ENTRYPOINT ["/opt/trajopt/bin/trajopt_driver"]
