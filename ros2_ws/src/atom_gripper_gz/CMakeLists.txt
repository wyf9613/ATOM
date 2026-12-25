cmake_minimum_required(VERSION 3.16)
project(atom_gripper_gz LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(atom_rack_pinion_coupling SHARED src/rack_pinion_coupling.cc)
target_compile_features(atom_rack_pinion_coupling PRIVATE cxx_std_17)
target_link_libraries(atom_rack_pinion_coupling PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register
)

install(TARGETS atom_rack_pinion_coupling
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/atom_gripper_gz.dsv.in")

ament_package()
