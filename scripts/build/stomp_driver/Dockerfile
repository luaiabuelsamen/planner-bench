# planner-bench/stomp: the ros-industrial STOMP library built from source, and planner-bench's driver for it.
# Build with scripts/build/build_stomp.sh (context: this directory). The base already has g++, cmake, git, Eigen 3.4 and
# console_bridge, so nothing is installed with apt; the final image is the base plus the driver binary.
FROM ros:humble-ros-base AS stomp-build
# github.com/ros-industrial/stomp, tag 0.1.2
ARG STOMP_COMMIT=d6d2ed866d34f173017d775e523d9b289d80f843
# github.com/ros-industrial/ros_industrial_cmake_boilerplate, tag 0.2.12: the version stomp 0.1.2 names in its
# dependencies.rosinstall (CMake macros only)
ARG RICB_COMMIT=68dfce6540427b7c9daf0cf056e94fe705690da2
ARG JOBS=2
RUN set -e; mkdir -p /build && cd /build \
 && git init -q ricb && cd ricb \
 && git fetch -q --depth 1 https://github.com/ros-industrial/ros_industrial_cmake_boilerplate.git ${RICB_COMMIT} \
 && git checkout -q FETCH_HEAD && test "$(git rev-parse HEAD)" = "${RICB_COMMIT}" \
 && cmake -S ros_industrial_cmake_boilerplate -B build -DCMAKE_INSTALL_PREFIX=/opt/stomp -DCMAKE_BUILD_TYPE=Release > /dev/null \
 && cmake --build build -j${JOBS} && cmake --install build > /dev/null \
 && cd /build && git init -q stomp && cd stomp \
 && git fetch -q --depth 1 https://github.com/ros-industrial/stomp.git ${STOMP_COMMIT} \
 && git checkout -q FETCH_HEAD && test "$(git rev-parse HEAD)" = "${STOMP_COMMIT}" \
 && cmake -S . -B build -DCMAKE_INSTALL_PREFIX=/opt/stomp -DCMAKE_PREFIX_PATH=/opt/stomp -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_SHARED_LIBS=OFF -DSTOMP_ENABLE_TESTING=OFF > /dev/null \
 && cmake --build build -j${JOBS} && cmake --install build > /dev/null \
 && rm -rf /build
COPY CMakeLists.txt main.cpp /src/stomp_driver/
RUN cmake -S /src/stomp_driver -B /tmp/driver_build -DCMAKE_PREFIX_PATH=/opt/stomp -DCMAKE_INSTALL_PREFIX=/opt/stomp \
      -DCMAKE_BUILD_TYPE=Release > /dev/null \
 && cmake --build /tmp/driver_build -j${JOBS} && cmake --install /tmp/driver_build > /dev/null && rm -rf /tmp/driver_build

FROM ros:humble-ros-base
ARG STOMP_COMMIT=d6d2ed866d34f173017d775e523d9b289d80f843
ARG RICB_COMMIT=68dfce6540427b7c9daf0cf056e94fe705690da2
COPY --from=stomp-build /opt/stomp/bin/stomp_driver /usr/local/bin/stomp_driver
LABEL planner_bench.stomp_commit=${STOMP_COMMIT} planner_bench.stomp_version=0.1.2 \
      planner_bench.ros_industrial_cmake_boilerplate_commit=${RICB_COMMIT}
ENTRYPOINT ["/usr/local/bin/stomp_driver"]
