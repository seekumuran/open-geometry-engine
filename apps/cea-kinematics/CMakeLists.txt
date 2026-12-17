# CEA-Kinematics-SWE: CloudCaisson Robotics Studio backend. Parent project (CloudCaisson) owns
# the toolchain, sanitizers, warnings and dependencies; this directory only adds targets.
#   blackbox::robotics  src/robotics   device registry, telemetry, topic bus, HAL, simulators
#   blackbox::gateway   src/gateway    Studio client frame/session/auth contracts
# Headers live in include/blackbox/{robotics,gateway}/ and are included as <blackbox/robotics/...>.
# CEA_ROOT is this directory wherever the parent project mounts it (the include paths below must not depend on its name).
set(CEA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")


add_subdirectory(src/geometry)
add_subdirectory(src/robotics)
add_subdirectory(src/recording)
add_subdirectory(src/analysis)
add_subdirectory(src/gateway)

# The Studio server (WebSocket transport + simulators) needs IXWebSocket, fetched on demand.
option(CEA_BUILD_STUDIO_SERVER "Build cea-studio-server (fetches IXWebSocket)" ON)
if(CEA_BUILD_STUDIO_SERVER)
  include(cmake/CeaStudioDeps.cmake)
  add_subdirectory(src/studio)
endif()

if(BLACKBOX_BUILD_TESTS)
  blackbox_add_test(blackbox_geometry_test
    SOURCES
      tests/geometry/mesh_test.cpp
      tests/geometry/stl_test.cpp
      tests/geometry/library_test.cpp
      tests/geometry/ogen_test.cpp
    LIBS
      blackbox::geometry
    TIMEOUT 120)
  # A stand-in Ogen.exe that speaks just enough PAI to exercise the real process channel (pipes, job object, deadlines, kill).
  add_executable(cea-fake-ogen tests/geometry/fake_ogen.cpp)
  target_compile_features(cea-fake-ogen PRIVATE cxx_std_20)
  target_compile_definitions(blackbox_geometry_test PRIVATE
    CEA_GEOMETRY_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/tests/geometry/fixtures"
    CEA_FAKE_OGEN="$<TARGET_FILE:cea-fake-ogen>")
  add_dependencies(blackbox_geometry_test cea-fake-ogen)

  blackbox_add_test(blackbox_robotics_test
    SOURCES
      tests/robotics/robotics_device_test.cpp
      tests/robotics/robotics_telemetry_test.cpp
      tests/robotics/robotics_bus_test.cpp
      tests/robotics/robotics_sim_test.cpp
      tests/robotics/virtual_sensor_test.cpp
      tests/robotics/virtual_device_test.cpp
      tests/robotics/geometry_integration_test.cpp
      tests/robotics/environment_raycast_test.cpp
      tests/robotics/reliability_test.cpp
      tests/robotics/gateway_test.cpp
    LIBS
      blackbox::adapters
      blackbox::gateway
      blackbox::geometry
      blackbox::ledger
      blackbox::policy
      blackbox::robotics)
endif()

if(CEA_BUILD_STUDIO_SERVER AND BLACKBOX_BUILD_TESTS)
  blackbox_add_test(cea_studio_integration_test
    SOURCES
      tests/studio/ws_integration_test.cpp
    LIBS
      cea::studio_transport
      ixwebsocket
    TIMEOUT 120)
endif()

if(BLACKBOX_BUILD_TESTS)
  blackbox_add_test(blackbox_recording_test
    SOURCES
      tests/recording/recorder_test.cpp
      tests/recording/player_test.cpp
      tests/recording/recording_service_test.cpp
      tests/recording/recording_gateway_test.cpp
      tests/recording/virtual_recording_test.cpp
    LIBS
      blackbox::gateway
      blackbox::ledger
      blackbox::policy
      blackbox::recording
      blackbox::robotics
      blackbox::storage
    TIMEOUT 120)
  target_compile_definitions(blackbox_recording_test PRIVATE
    CEA_RECORDING_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/tests/recording/fixtures")

  blackbox_add_test(blackbox_analysis_test
    SOURCES
      tests/analysis/analysis_test.cpp
    LIBS
      blackbox::analysis
      blackbox::recording
      blackbox::robotics
      blackbox::storage
    TIMEOUT 120)
  target_compile_definitions(blackbox_analysis_test PRIVATE
    CEA_RECORDING_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/tests/recording/fixtures")
endif()

# Recording benchmark (no external benchmark library): measures the recorder, reader and player on real disk.
add_executable(cea-recording-bench bench/recording_bench.cpp)
target_link_libraries(cea-recording-bench PRIVATE blackbox::recording blackbox::warnings)
if(WIN32)
  target_link_libraries(cea-recording-bench PRIVATE psapi)
endif()

# Virtual-device benchmark: sensor models, fleet scaling through the real manager/bus/policy/ledger, and recording.
add_executable(cea-virtual-bench bench/virtual_bench.cpp)
target_link_libraries(cea-virtual-bench PRIVATE blackbox::recording blackbox::robotics blackbox::warnings)
if(WIN32)
  target_link_libraries(cea-virtual-bench PRIVATE psapi)
endif()

# Intelligence benchmark: analysis engine cost, recording analysis throughput/memory/determinism, and impact on pump and recorder.
add_executable(cea-analysis-bench bench/analysis_bench.cpp)
target_link_libraries(cea-analysis-bench PRIVATE blackbox::analysis blackbox::recording blackbox::robotics blackbox::warnings)
if(WIN32)
  target_link_libraries(cea-analysis-bench PRIVATE psapi)
endif()

# Geometry benchmark: triangle-mesh BVH build, ray / collision / distance latency, and full LiDAR scans against meshes vs analytic shapes.
add_executable(cea-geometry-bench bench/geometry_bench.cpp)
target_link_libraries(cea-geometry-bench PRIVATE blackbox::geometry blackbox::robotics blackbox::warnings)
if(WIN32)
  target_link_libraries(cea-geometry-bench PRIVATE psapi)
endif()

# ---------------------------------------------------------------------------------------------------------------------------------
# Release packaging (M9). `cmake --install <build> --component cea --prefix <dir>` installs the runnable application; the
# scripts in scripts/ (package.py, uninstall.py, smoke_install.py, cea_launch.py) build, verify and run the package. Nothing here
# adds a backend, a database, a transport or a security mechanism: the installed binaries are the ones built above.
# ---------------------------------------------------------------------------------------------------------------------------------
# A MinGW (LLVM-MinGW) build links libc++ and libunwind dynamically by default; a machine without that toolchain then cannot start the
# binaries. Release builds without sanitizers therefore link them statically. (Sanitizer builds keep the default.)
if(MINGW AND NOT BLACKBOX_ENABLE_ASAN AND NOT BLACKBOX_ENABLE_UBSAN AND NOT BLACKBOX_ENABLE_TSAN)
  set(_cea_static_default ON)
else()
  set(_cea_static_default OFF)
endif()
option(CEA_STATIC_RUNTIME "Link the installed CEA executables with a static C++ runtime (no libc++.dll / libunwind.dll to ship)" ${_cea_static_default})
if(CEA_STATIC_RUNTIME)
  foreach(_t cea-geometry cea-studio-server)
    if(TARGET ${_t})
      target_link_options(${_t} PRIVATE -static)
    endif()
  endforeach()
endif()

if(TARGET cea-studio-server)
  install(TARGETS cea-studio-server cea-geometry RUNTIME DESTINATION bin COMPONENT cea)
  install(PROGRAMS scripts/cea_launch.py scripts/uninstall.py DESTINATION bin COMPONENT cea)
  install(FILES README.md RELEASE_NOTES.md DESTINATION share/cea-kinematics COMPONENT cea)
  install(FILES "${PROJECT_SOURCE_DIR}/LICENSE" "${PROJECT_SOURCE_DIR}/NOTICE" DESTINATION share/cea-kinematics COMPONENT cea)
  install(DIRECTORY docs/ DESTINATION share/cea-kinematics/docs COMPONENT cea FILES_MATCHING PATTERN "*.md")
  # The Studio UI is a static bundle (npm run build in ui/). It is installed when it has been built; the package script requires it.
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/ui/dist/index.html")
    install(DIRECTORY ui/dist/ DESTINATION share/cea-kinematics/ui COMPONENT cea)
  else()
    message(STATUS "CEA: ui/dist not built (cd software/ui && npm ci && npm run build): the UI will not be installed")
  endif()
endif()
