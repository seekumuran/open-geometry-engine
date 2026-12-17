# bb-geometry: the robotics side of geometry. Immutable triangle meshes with a deterministic BVH, a validated STL reader
# (OGEN's export format), the geometry manifest / confined geometry directory, and the optional OGEN PAI process adapter.
# Reuses bb-saga (SHA-256) and bb-contracts (strict JSON). OGEN itself is never linked: it is consumed as files and,
# optionally, as a separate process speaking its documented PAI protocol.

add_library(blackbox_geometry STATIC
  library.cpp
  mesh.cpp
  ogen_pai.cpp
  ogen_process.cpp
  stl.cpp)
add_library(blackbox::geometry ALIAS blackbox_geometry)

set_target_properties(blackbox_geometry PROPERTIES OUTPUT_NAME bb-geometry)

target_include_directories(blackbox_geometry
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
  PUBLIC
    "$<BUILD_INTERFACE:${CEA_ROOT}/include>")

target_compile_features(blackbox_geometry PUBLIC cxx_std_20)
target_link_libraries(blackbox_geometry
  PUBLIC  blackbox::saga blackbox::contracts
  PRIVATE blackbox::warnings)

# Offline import tool: validates STL, writes the manifest, and (optionally) drives OGEN. No geometry logic of its own.
add_executable(cea-geometry tool/cea_geometry.cpp)
target_link_libraries(cea-geometry PRIVATE blackbox::geometry blackbox::warnings)
target_include_directories(cea-geometry PRIVATE "${PROJECT_BINARY_DIR}/generated/include")  # blackbox/version.hpp
target_compile_definitions(cea-geometry PRIVATE CEA_BUILD_CONFIG="$<CONFIG>")
