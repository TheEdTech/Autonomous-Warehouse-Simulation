cmake_minimum_required(VERSION 3.16)
project(warehouse_suction_attachment LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Support the Gazebo libraries bundled with ROS 2 Jazzy as well as a system
# Harmonic installation. Their dependencies live in sibling vendor prefixes.
file(GLOB ROS_GZ_VENDOR_PREFIXES "/opt/ros/jazzy/opt/*_vendor")
list(PREPEND CMAKE_PREFIX_PATH ${ROS_GZ_VENDOR_PREFIXES})
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
add_library(SuctionAttachment SHARED SuctionAttachment.cc)
target_link_libraries(SuctionAttachment PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
