# bb-robotics: robotics domain model, device registry, telemetry messages, topic bus, hardware
# abstraction layer and deterministic simulators. Reuses bb-adapters (Record/Issues), bb-policy
# (identity + authorization) and bb-ledger (audit); adds no external dependency.

add_library(blackbox_robotics STATIC
  access.cpp
  bus.cpp
  device.cpp
  environment.cpp
  faults.cpp
  geometry_service.cpp
  manager.cpp
  registry.cpp
  sensors.cpp
  sim.cpp
  telemetry.cpp
  vehicle.cpp)
add_library(blackbox::robotics ALIAS blackbox_robotics)

set_target_properties(blackbox_robotics PROPERTIES OUTPUT_NAME bb-robotics)

target_include_directories(blackbox_robotics
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
  PUBLIC
    "$<BUILD_INTERFACE:${CEA_ROOT}/include>")

target_compile_features(blackbox_robotics PUBLIC cxx_std_20)
target_link_libraries(blackbox_robotics
  PUBLIC  blackbox::adapters blackbox::policy blackbox::ledger blackbox::geometry
  PRIVATE blackbox::warnings)
