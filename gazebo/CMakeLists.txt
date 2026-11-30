cmake_minimum_required(VERSION 3.16)
project(marsdog_gazebo LANGUAGES CXX)

find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)

add_library(marsdog_gazebo SHARED MarsdogController.cc)
target_compile_features(marsdog_gazebo PRIVATE cxx_std_17)
target_link_libraries(marsdog_gazebo PRIVATE
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
)
