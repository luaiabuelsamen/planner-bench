# The Descartes + TrajOpt driver. Built inside the image (see Dockerfile); needs tesseract (core components and the
# KDL kinematics), trajopt_common, trajopt_sco, trajopt, OSQP and descartes_light on CMAKE_PREFIX_PATH.
cmake_minimum_required(VERSION 3.18)
project(descartes_driver CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(tesseract REQUIRED COMPONENTS common geometry scene_graph state_solver collision collision_bullet srdf urdf kinematics kinematics_kdl environment)
find_package(trajopt_common REQUIRED)
find_package(trajopt_sco REQUIRED)
find_package(trajopt REQUIRED)
find_package(osqp REQUIRED)
find_package(console_bridge REQUIRED)
find_package(descartes_light REQUIRED)
add_executable(descartes_driver main.cpp)
target_link_libraries(descartes_driver PRIVATE descartes::descartes_light trajopt::trajopt trajopt::trajopt_sco trajopt::trajopt_common
                      tesseract::environment tesseract::collision tesseract::kinematics_kdl tesseract::kinematics
                      tesseract::state_solver tesseract::scene_graph tesseract::geometry tesseract::common osqp::osqp
                      console_bridge::console_bridge)
install(TARGETS descartes_driver RUNTIME DESTINATION bin)
