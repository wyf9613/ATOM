cmake_minimum_required(VERSION 3.16)
project(atom_narrowphase_diag LANGUAGES CXX)
find_package(gz-physics7 REQUIRED COMPONENTS sdf)
find_package(Bullet REQUIRED)
add_executable(probe_narrowphase probe_narrowphase.cc)
target_compile_features(probe_narrowphase PRIVATE cxx_std_17)
target_include_directories(probe_narrowphase PRIVATE ${BULLET_INCLUDE_DIRS})
target_link_libraries(probe_narrowphase PRIVATE
  gz-physics7::gz-physics7-sdf
  ${BULLET_COLLISION_LIBRARY}
  ${BULLET_MATH_LIBRARY})
add_executable(prove_voronoi prove_voronoi.cc)
target_compile_features(prove_voronoi PRIVATE cxx_std_17)
target_include_directories(prove_voronoi PRIVATE ${BULLET_INCLUDE_DIRS})
target_link_libraries(prove_voronoi PRIVATE
  gz-physics7::gz-physics7-sdf
  ${BULLET_COLLISION_LIBRARY}
  ${BULLET_MATH_LIBRARY})
