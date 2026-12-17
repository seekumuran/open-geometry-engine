# bb-recording: persistent telemetry recording (CEAREC v1) and deterministic playback, built on the existing
# storage::lsm::FileSystem / LogStorage (exclusive, syncable, fault-injectable) and the robotics message model.

add_library(blackbox_recording STATIC
  format.cpp
  player.cpp
  reader.cpp
  recorder.cpp
  service.cpp)
add_library(blackbox::recording ALIAS blackbox_recording)

set_target_properties(blackbox_recording PROPERTIES OUTPUT_NAME bb-recording)

target_include_directories(blackbox_recording
  PUBLIC
    "$<BUILD_INTERFACE:${CEA_ROOT}/include>")

target_compile_features(blackbox_recording PUBLIC cxx_std_20)
target_link_libraries(blackbox_recording
  PUBLIC  blackbox::robotics blackbox::storage
  PRIVATE blackbox::wire blackbox::warnings)
