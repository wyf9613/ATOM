cmake_minimum_required(VERSION 3.16)
project(atom_mobile_manip_helpers LANGUAGES CXX)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)

add_library(atom_mobile_trace SHARED mobile_trace.cc)
target_compile_features(atom_mobile_trace PRIVATE cxx_std_17)
target_link_libraries(atom_mobile_trace PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register
  gz-transport13::gz-transport13
)
