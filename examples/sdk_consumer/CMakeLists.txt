# An application built against an INSTALLED OGEN SDK: nothing here refers to the OGEN
# source tree. Configure with the SDK's prefix on CMAKE_PREFIX_PATH:
#
#   cmake -S . -B build -DCMAKE_PREFIX_PATH=<sdk prefix> -DCMAKE_BUILD_TYPE=Release
#   cmake --build build --config Release
#   build/Release/sdk_consumer --headless       (or build/sdk_consumer on single-config generators)
cmake_minimum_required(VERSION 3.25)
project(OgenSdkConsumer LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OGEN 2.0 CONFIG REQUIRED)
message(STATUS "OGEN ${OGEN_VERSION} (${OGEN_PHYSICS_BACKEND} physics) from ${OGEN_ROOT_DIR}")

add_executable(sdk_consumer main.cpp)
target_link_libraries(sdk_consumer PRIVATE Ogen::Editor)   # includes Ogen::Core and Ogen::Cad
ogen_copy_runtime(sdk_consumer)                           # Windows: OgenCad + Open CASCADE (+ PhysX) DLLs next to the exe
