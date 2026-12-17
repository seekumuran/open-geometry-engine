# cea-studio-server: loopback WebSocket transport for the Studio UI over bb-gateway, with
# simulated devices. Transport concerns (ws_transport) are separate from robotics logic.

add_library(cea_studio_transport STATIC
  dev_stack.cpp
  ws_transport.cpp)
add_library(cea::studio_transport ALIAS cea_studio_transport)
target_include_directories(cea_studio_transport PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_features(cea_studio_transport PUBLIC cxx_std_20)
target_link_libraries(cea_studio_transport
  PUBLIC  blackbox::gateway blackbox::geometry blackbox::robotics ixwebsocket
  PRIVATE blackbox::warnings)

add_executable(cea-studio-server main.cpp)
target_link_libraries(cea-studio-server PRIVATE cea::studio_transport blackbox::warnings)
target_include_directories(cea-studio-server PRIVATE "${PROJECT_BINARY_DIR}/generated/include")  # blackbox/version.hpp
target_compile_definitions(cea-studio-server PRIVATE CEA_BUILD_CONFIG="$<CONFIG>")
