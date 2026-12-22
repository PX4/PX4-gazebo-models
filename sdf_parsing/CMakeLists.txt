cmake_minimum_required(VERSION 3.22)
project(check_sdf CXX)

# The package is sdformat14 in Gazebo Harmonic and sdformat in Jetty
find_package(sdformat NAMES sdformat sdformat14 REQUIRED)

add_executable(check_sdf check_sdf.cc)
target_link_libraries(check_sdf ${SDFormat_LIBRARIES})
