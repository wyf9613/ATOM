cmake_minimum_required(VERSION 3.16)
project(atom_dart_mimic LANGUAGES CXX)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(rack_pinion_coupling SHARED rack_pinion_coupling.cc)
target_compile_features(rack_pinion_coupling PRIVATE cxx_std_17)
target_link_libraries(rack_pinion_coupling PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register)

add_library(dart_mimic_test_helpers SHARED test_helpers.cc)
target_compile_features(dart_mimic_test_helpers PRIVATE cxx_std_17)
target_link_libraries(dart_mimic_test_helpers PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register)
