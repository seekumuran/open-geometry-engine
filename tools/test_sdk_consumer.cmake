# ctest SdkConsumer (cmake -P): installs the SDK component of the build into WORK/sdk, copies the
# consumer example out of the source tree into WORK/src, configures it against the installed
# package only (CMAKE_PREFIX_PATH = WORK/sdk), builds it and runs `sdk_consumer --headless`.
#   -DBUILD_DIR= -DCONFIG= -DWORK= -DSOURCE= -DGENERATOR= [-DPLATFORM=] [-DC_COMPILER= -DCXX_COMPILER=]
cmake_minimum_required(VERSION 3.25)
foreach(v BUILD_DIR CONFIG WORK SOURCE GENERATOR)
    if(NOT DEFINED ${v} OR "${${v}}" STREQUAL "")
        message(FATAL_ERROR "test_sdk_consumer: -D${v}= is required")
    endif()
endforeach()
file(REMOVE_RECURSE ${WORK})
file(MAKE_DIRECTORY ${WORK})

set(ENV{OGEN_LOCAL_INSTALL} 1)   # a test install (allowed on development toolchains)
execute_process(COMMAND ${CMAKE_COMMAND} --install ${BUILD_DIR} --config ${CONFIG} --prefix ${WORK}/sdk --component sdk
                RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(NOT r EQUAL 0)
    message(FATAL_ERROR "SDK install failed (${r}):\n${out}\n${err}")
endif()
foreach(f lib/cmake/ogen/ogen-config.cmake lib/cmake/ogen/ogen-config-version.cmake lib/cmake/ogen/ogen-targets.cmake
          include/Ogen/Version.h include/Ogen/Scene/Scene.h include/OgenEditor/EditorApp.h include/glm/vec3.hpp include/entt/entt.hpp
          include/imgui/imgui.h share/ogen/LICENSE share/ogen/SDK.md share/ogen/BUILD_INFO.txt)
    if(NOT EXISTS ${WORK}/sdk/${f})
        message(FATAL_ERROR "SDK install is missing ${f}")
    endif()
endforeach()
# the installed targets must not point into the source or build tree
file(GLOB target_files ${WORK}/sdk/lib/cmake/ogen/*.cmake)
get_filename_component(source_root ${SOURCE}/../.. ABSOLUTE)
foreach(f ${target_files})
    file(READ ${f} text)
    string(FIND "${text}" "${source_root}" at)
    if(NOT at EQUAL -1)
        message(FATAL_ERROR "installed package file ${f} refers to the source tree ${source_root}")
    endif()
    string(FIND "${text}" "${BUILD_DIR}" at)
    if(NOT at EQUAL -1)
        message(FATAL_ERROR "installed package file ${f} refers to the build tree ${BUILD_DIR}")
    endif()
endforeach()

file(COPY ${SOURCE}/ DESTINATION ${WORK}/src)
set(configure ${CMAKE_COMMAND} -S ${WORK}/src -B ${WORK}/build -G ${GENERATOR} -DCMAKE_PREFIX_PATH=${WORK}/sdk -DCMAKE_BUILD_TYPE=${CONFIG})
if(PLATFORM)
    list(APPEND configure -A ${PLATFORM})
endif()
if(C_COMPILER AND NOT GENERATOR MATCHES "Visual Studio")
    list(APPEND configure -DCMAKE_C_COMPILER=${C_COMPILER} -DCMAKE_CXX_COMPILER=${CXX_COMPILER})
endif()
execute_process(COMMAND ${configure} RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(NOT r EQUAL 0)
    message(FATAL_ERROR "consumer configure failed (${r}):\n${out}\n${err}")
endif()
execute_process(COMMAND ${CMAKE_COMMAND} --build ${WORK}/build --config ${CONFIG} --parallel RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(NOT r EQUAL 0)
    message(FATAL_ERROR "consumer build failed (${r}):\n${out}\n${err}")
endif()
find_program(consumer NAMES sdk_consumer PATHS ${WORK}/build/${CONFIG} ${WORK}/build NO_DEFAULT_PATH)
if(NOT consumer)
    message(FATAL_ERROR "sdk_consumer was not built")
endif()
execute_process(COMMAND ${consumer} --headless WORKING_DIRECTORY ${WORK} RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
message(STATUS "${out}")
if(NOT r EQUAL 0 OR NOT out MATCHES "OGEN SDK consumer: OK")
    # the shared libraries the program resolved (or did not): the usual cause on Linux / macOS
    set(libs "")
    if(APPLE)
        execute_process(COMMAND otool -L ${consumer} ${WORK}/sdk/lib/libOgenCad.dylib OUTPUT_VARIABLE libs ERROR_VARIABLE libs)
        execute_process(COMMAND otool -l ${consumer} OUTPUT_VARIABLE loads ERROR_VARIABLE loads)
        string(REGEX MATCHALL "path [^\n]*" rpaths "${loads}")
        string(APPEND libs "consumer LC_RPATH: ${rpaths}\n")
    elseif(UNIX)
        execute_process(COMMAND ldd ${consumer} OUTPUT_VARIABLE libs ERROR_VARIABLE libs)
    endif()
    message(FATAL_ERROR "sdk_consumer --headless failed (${r}):\n${out}\n${err}\nshared libraries:\n${libs}")
endif()

# A project written before the rename (PHISIKS) still configures, builds and runs against the SDK.
file(MAKE_DIRECTORY ${WORK}/compat_src)
file(WRITE ${WORK}/compat_src/CMakeLists.txt [=[
cmake_minimum_required(VERSION 3.25)
project(PhisiksCompatConsumer LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(PHISIKS 2.0 CONFIG REQUIRED)
add_executable(compat_consumer main.cpp)
target_link_libraries(compat_consumer PRIVATE Phisiks::Core Phisiks::Cad)
phisiks_copy_runtime(compat_consumer)
]=])
file(WRITE ${WORK}/compat_src/main.cpp [=[
#include "Phisiks/Cad/Document.h"
#include "Phisiks/Scene/Scene.h"
#include "Phisiks/Version.h"
#include <cstdio>
int main() {
    Phisiks::Scene scene("compat");
    scene.CreateEntity("A");
    Phisiks::Cad::Document doc;
    const bool ok = scene.EntityCount() >= 1 && doc.SetParameter("w", "2") && PHISIKS_VERSION == OGEN_VERSION;
    std::printf("PHISIKS compatibility consumer: %s (version %s)\n", ok ? "OK" : "FAILED", PHISIKS_VERSION_STRING);
    return ok ? 0 : 1;
}
]=])
set(compat_configure ${CMAKE_COMMAND} -S ${WORK}/compat_src -B ${WORK}/compat_build -G ${GENERATOR} -DCMAKE_PREFIX_PATH=${WORK}/sdk -DCMAKE_BUILD_TYPE=${CONFIG})
if(PLATFORM)
    list(APPEND compat_configure -A ${PLATFORM})
endif()
if(C_COMPILER AND NOT GENERATOR MATCHES "Visual Studio")
    list(APPEND compat_configure -DCMAKE_C_COMPILER=${C_COMPILER} -DCMAKE_CXX_COMPILER=${CXX_COMPILER})
endif()
execute_process(COMMAND ${compat_configure} RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(NOT r EQUAL 0)
    message(FATAL_ERROR "compatibility consumer configure failed (${r}):\n${out}\n${err}")
endif()
execute_process(COMMAND ${CMAKE_COMMAND} --build ${WORK}/compat_build --config ${CONFIG} --parallel RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(NOT r EQUAL 0)
    message(FATAL_ERROR "compatibility consumer build failed (${r}):\n${out}\n${err}")
endif()
find_program(compat NAMES compat_consumer PATHS ${WORK}/compat_build/${CONFIG} ${WORK}/compat_build NO_DEFAULT_PATH)
execute_process(COMMAND ${compat} RESULT_VARIABLE r OUTPUT_VARIABLE out ERROR_VARIABLE err)
message(STATUS "${out}")
if(NOT r EQUAL 0 OR NOT out MATCHES "PHISIKS compatibility consumer: OK")
    message(FATAL_ERROR "compatibility consumer failed (${r}):\n${out}\n${err}")
endif()
message(STATUS "SDK consumer: installed, configured against the package, built and run (also under the pre-1.1 PHISIKS names)")
