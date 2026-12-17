# bb-gateway (foundation): transport-independent frame/session/authentication contracts for
# CloudCaisson Studio clients. No socket server yet.

add_library(blackbox_gateway STATIC
  gateway.cpp
  recording_channel.cpp)
add_library(blackbox::gateway ALIAS blackbox_gateway)

set_target_properties(blackbox_gateway PROPERTIES OUTPUT_NAME bb-gateway)

target_include_directories(blackbox_gateway
  PUBLIC
    "$<BUILD_INTERFACE:${CEA_ROOT}/include>")

target_compile_features(blackbox_gateway PUBLIC cxx_std_20)
target_link_libraries(blackbox_gateway
  PUBLIC  blackbox::robotics blackbox::recording blackbox::analysis blackbox::policy
  PRIVATE blackbox::warnings)
