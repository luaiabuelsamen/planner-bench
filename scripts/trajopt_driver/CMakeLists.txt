# The TrajOpt driver: tesseract-robotics/trajopt behind a line protocol. Built inside the image (see Dockerfile);
# needs tesseract (core components), trajopt_common, trajopt_sco, trajopt and OSQP on CMAKE_PREFIX_PATH.
cmake_minimum_required(VERSION 3.18)
project(trajopt_driver CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(tesseract REQUIRED COMPONENTS common geometry scene_graph state_solver collision collision_bullet srdf urdf kinematics environment)
find_package(trajopt_common REQUIRED)
find_package(trajopt_sco REQUIRED)
find_package(trajopt REQUIRED)
find_package(osqp REQUIRED)
find_package(console_bridge REQUIRED)
add_executable(trajopt_driver main.cpp)
target_link_libraries(trajopt_driver PRIVATE trajopt::trajopt trajopt::trajopt_sco trajopt::trajopt_common
                      tesseract::environment tesseract::collision tesseract::kinematics tesseract::state_solver
                      tesseract::scene_graph tesseract::geometry tesseract::common osqp::osqp console_bridge::console_bridge)
install(TARGETS trajopt_driver RUNTIME DESTINATION bin)
