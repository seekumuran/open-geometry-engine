# OGEN: CMake build (Windows / Linux / macOS).
#
# Targets
#   OgenCore        static library: the engine (engine/include public API, engine/src private)
#   OgenImGui       static library: Dear ImGui + GLFW/OpenGL3 backends + ImGuizmo (vendor/)
#   OgenLua         static library: Lua 5.4 (vendor/lua, C)
#   OgenEditor      static library: the editor (apps/editor/src), reused by every app below
#   OGEN            the OGEN editor (apps/editor)
#   OgenSamples     the engine sample scenes in the editor (examples/samples)
#   Showcase01..04     four standalone demo programs (examples/0N_*)
#   OgenRuntimeTests  runtime verification harness (tests/runtime): the editor, samples and showcases
#   OgenUnitTests   headless unit tests (tests/unit)
#   assetgen           regenerates the CC0 engine / example assets in assets/
#   glprobe, stacksample (Windows), check_layering   tools
#
# Backends (cache options)
#   OGEN_PHYSICS_BACKEND  PhysX | Native   PhysX: Windows default (vendored MSVC binaries), or any
#                                             platform with the vcpkg "physx" port; Native: the
#                                             built-in solver (macOS and Linux default)
#   OGEN_AUDIO_BACKEND    WASAPI | miniaudio
#   OGEN_OUTPUT_DIR       executables go to <dir>/<config> (default Build/bin)
#   OGEN_BUNDLED_GLFW     ON: always build GLFW from source as a static library (release packages:
#                            no libglfw shared library needed on the user's machine)
# Release package: cmake --install / cpack (see "Install + package" below and docs/BUILD.md).
# Dependencies: vendor/ (python tools/fetch_deps.py downloads the portable ones; see docs/BUILD.md).

cmake_minimum_required(VERSION 3.25)
project(OGEN VERSION 2.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(OGEN_ROOT   ${CMAKE_CURRENT_SOURCE_DIR})

# Options were named PHISIKS_* before the 1.1 rename to OGEN: a -DPHISIKS_<name> given on the command
# line (or found in an old cache) still sets OGEN_<name>, with a deprecation message.
foreach(_name VENDOR PHYSICS_BACKEND AUDIO_BACKEND OUTPUT_DIR ALLOW_PREVIEW_TOOLCHAIN BUNDLED_GLFW OCCT_DIR CAD_KERNEL TEST_SKIP_RENDER INSTALL_SDK)
    if(DEFINED PHISIKS_${_name} AND NOT DEFINED OGEN_${_name})
        message(DEPRECATION "PHISIKS_${_name} is now OGEN_${_name} (PHISIKS was renamed OGEN in 1.1.0)")
        set(OGEN_${_name} "${PHISIKS_${_name}}" CACHE STRING "" FORCE)
    endif()
endforeach()
unset(_name)
set(OGEN_VENDOR ${OGEN_ROOT}/vendor CACHE PATH "Third-party dependency folder (tools/fetch_deps.py)")
set(OGEN_LIBCFG $<IF:$<CONFIG:Debug>,debug,release>)

if(WIN32 AND MSVC AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(OGEN_DEFAULT_PHYSICS PhysX)
    set(OGEN_DEFAULT_AUDIO WASAPI)
else()
    set(OGEN_DEFAULT_PHYSICS Native)
    set(OGEN_DEFAULT_AUDIO miniaudio)
endif()
set(OGEN_PHYSICS_BACKEND ${OGEN_DEFAULT_PHYSICS} CACHE STRING "Rigid-body backend: PhysX or Native")
set_property(CACHE OGEN_PHYSICS_BACKEND PROPERTY STRINGS PhysX Native)
set(OGEN_AUDIO_BACKEND ${OGEN_DEFAULT_AUDIO} CACHE STRING "Audio device backend: WASAPI or miniaudio")
set_property(CACHE OGEN_AUDIO_BACKEND PROPERTY STRINGS WASAPI miniaudio)
set(OGEN_OUTPUT_DIR ${OGEN_ROOT}/Build/bin CACHE PATH "Executable output root")
if(OGEN_AUDIO_BACKEND STREQUAL "WASAPI" AND NOT WIN32)
    message(FATAL_ERROR "WASAPI is Windows-only; use -DOGEN_AUDIO_BACKEND=miniaudio")
endif()
message(STATUS "OGEN: physics ${OGEN_PHYSICS_BACKEND}, audio ${OGEN_AUDIO_BACKEND}, output ${OGEN_OUTPUT_DIR}")

# ---------------------------------------------------------------------------------------------
# Build provenance. Every package carries BUILD_INFO.txt (version, commit, toolchain, backends,
# CI run). A pre-release toolchain (Visual Studio Preview / Insiders, a CMake release candidate)
# must not produce release packages: the install step fails unless OGEN_ALLOW_PREVIEW_TOOLCHAIN
# is ON, and such a package is then named "...-preview-toolchain" so it can't pass for a release.
# ---------------------------------------------------------------------------------------------
set(OGEN_PREVIEW_TOOLCHAIN_REASONS "")
if(CMAKE_VERSION MATCHES "-rc|-g[0-9a-f]+|-dirty")   # release candidates and development builds
    list(APPEND OGEN_PREVIEW_TOOLCHAIN_REASONS "CMake ${CMAKE_VERSION} is not a release")
endif()
if(MSVC)
    foreach(path "${CMAKE_GENERATOR_INSTANCE}" "${CMAKE_CXX_COMPILER}")
        if(path MATCHES "[Ii]nsiders|[Pp]review")
            list(APPEND OGEN_PREVIEW_TOOLCHAIN_REASONS "Visual Studio pre-release (${path})")
            break()
        endif()
    endforeach()
endif()
option(OGEN_ALLOW_PREVIEW_TOOLCHAIN "Allow packaging with a pre-release toolchain (local testing only; never publish)" OFF)
set(OGEN_GIT_COMMIT "unknown")
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse HEAD WORKING_DIRECTORY ${OGEN_ROOT}
                    OUTPUT_VARIABLE OGEN_GIT_COMMIT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    execute_process(COMMAND ${GIT_EXECUTABLE} status --porcelain --untracked-files=no WORKING_DIRECTORY ${OGEN_ROOT}
                    OUTPUT_VARIABLE OGEN_GIT_DIRTY OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(OGEN_GIT_DIRTY)
        string(APPEND OGEN_GIT_COMMIT " (uncommitted changes at configure time)")
    endif()
endif()
if(DEFINED ENV{GITHUB_RUN_ID})
    set(OGEN_BUILD_ORIGIN "GitHub Actions: $ENV{GITHUB_SERVER_URL}/$ENV{GITHUB_REPOSITORY}/actions/runs/$ENV{GITHUB_RUN_ID} (workflow $ENV{GITHUB_WORKFLOW}, ref $ENV{GITHUB_REF_NAME})")
else()
    set(OGEN_BUILD_ORIGIN "local build (not CI)")
endif()
if(OGEN_PREVIEW_TOOLCHAIN_REASONS)
    string(REPLACE ";" "; " OGEN_PREVIEW_TEXT "${OGEN_PREVIEW_TOOLCHAIN_REASONS}")
    set(OGEN_TOOLCHAIN_STATUS "PRE-RELEASE: ${OGEN_PREVIEW_TEXT}. NOT FOR PUBLIC RELEASE.")
    message(WARNING "OGEN: pre-release toolchain (${OGEN_PREVIEW_TEXT}). Packages from this build are blocked unless OGEN_ALLOW_PREVIEW_TOOLCHAIN=ON, and must never be published.")
else()
    set(OGEN_TOOLCHAIN_STATUS "released")
endif()

# The vendored PhysX libraries use the dynamic CRT.
if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")
endif()

find_package(Threads REQUIRED)

# ---------------------------------------------------------------------------------------------
# Third-party (see THIRD_PARTY_NOTICES.md): glad, GLFW, glm, EnTT, stb_image(_write), Dear ImGui,
# ImGuizmo, miniaudio, nlohmann/json, Lua 5.4, NVIDIA PhysX 5 (optional backend).
# ---------------------------------------------------------------------------------------------
foreach(dep glad/src/gl.c glm/glm/glm.hpp entt/entt.hpp stb_image/stb_image.h imgui/imgui.h imguizmo/ImGuizmo.h nlohmann/json.hpp miniaudio/miniaudio.h lua/src/lua.h)
    if(NOT EXISTS ${OGEN_VENDOR}/${dep})
        message(FATAL_ERROR "vendor/${dep} is missing: run 'python tools/fetch_deps.py' (see docs/BUILD.md)")
    endif()
endforeach()

# GLFW: vendored prebuilt on Windows; a system / package-manager install elsewhere, else fetched.
add_library(ogen_glfw INTERFACE)
set(OGEN_SDK_DEPENDENCIES "")          # find_dependency() lines for the installed package config
set(OGEN_SDK_EXTRA_LIBS "")            # vendored static libraries copied into the SDK's lib/
option(OGEN_BUNDLED_GLFW "Build GLFW from source (static) instead of using a system or vendored GLFW" OFF)
if(WIN32 AND EXISTS ${OGEN_VENDOR}/GLFW/lib AND NOT OGEN_BUNDLED_GLFW)
    set(OGEN_GLFW_VENDORED ON)
    target_include_directories(ogen_glfw INTERFACE $<BUILD_INTERFACE:${OGEN_VENDOR}/GLFW/include>)
    target_link_libraries(ogen_glfw INTERFACE
        $<BUILD_INTERFACE:${OGEN_VENDOR}/GLFW/lib/${OGEN_LIBCFG}/glfw3.lib>
        $<INSTALL_INTERFACE:$<INSTALL_PREFIX>/lib/glfw3.lib>
        opengl32 user32 gdi32 shell32)
    list(APPEND OGEN_SDK_EXTRA_LIBS ${OGEN_VENDOR}/GLFW/lib/release/glfw3.lib)
else()
    if(NOT OGEN_BUNDLED_GLFW)
        find_package(glfw3 3.3 QUIET)
    endif()
    if(NOT OGEN_BUNDLED_GLFW AND glfw3_FOUND)
        string(APPEND OGEN_SDK_DEPENDENCIES "find_dependency(glfw3 3.3)\n")
    endif()
    if(OGEN_BUNDLED_GLFW OR NOT glfw3_FOUND)
        set(OGEN_GLFW_FETCHED ON)
        include(FetchContent)
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
        set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
        FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.4 GIT_SHALLOW TRUE)
        FetchContent_MakeAvailable(glfw)
    endif()
    find_package(OpenGL REQUIRED)
    string(APPEND OGEN_SDK_DEPENDENCIES "find_dependency(OpenGL)\n")
    target_link_libraries(ogen_glfw INTERFACE glfw OpenGL::GL)
endif()

# PhysX
set(OGEN_RUNTIME_DLLS)
if(OGEN_PHYSICS_BACKEND STREQUAL "PhysX")
    add_library(ogen_physx INTERFACE)
    if(WIN32 AND EXISTS ${OGEN_VENDOR}/physx/lib)
        target_include_directories(ogen_physx INTERFACE $<BUILD_INTERFACE:${OGEN_VENDOR}/physx/include> $<BUILD_INTERFACE:${OGEN_VENDOR}/physx/include/physx>)
        foreach(lib PhysX_64 PhysXCommon_64 PhysXCooking_64 PhysXFoundation_64 PhysXExtensions_static_64 PhysXPvdSDK_static_64 PhysXCharacterKinematic_static_64)
            target_link_libraries(ogen_physx INTERFACE
                $<BUILD_INTERFACE:${OGEN_VENDOR}/physx/lib/${OGEN_LIBCFG}/${lib}.lib>
                $<INSTALL_INTERFACE:$<INSTALL_PREFIX>/lib/${lib}.lib>)
            list(APPEND OGEN_SDK_EXTRA_LIBS ${OGEN_VENDOR}/physx/lib/release/${lib}.lib)
        endforeach()
        file(GLOB OGEN_RUNTIME_DLLS ${OGEN_VENDOR}/DLLs/*.dll)
    else()
        # vcpkg: `vcpkg install physx`, configure with CMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake
        find_package(unofficial-omniverse-physx-sdk CONFIG REQUIRED)
        string(APPEND OGEN_SDK_DEPENDENCIES "find_dependency(unofficial-omniverse-physx-sdk CONFIG)\n")
        target_link_libraries(ogen_physx INTERFACE unofficial::omniverse-physx-sdk::sdk)
    endif()
endif()

# Dear ImGui + backends + ImGuizmo (warnings off: third-party code).
add_library(OgenImGui STATIC
    ${OGEN_VENDOR}/imgui/imgui.cpp ${OGEN_VENDOR}/imgui/imgui_draw.cpp
    ${OGEN_VENDOR}/imgui/imgui_tables.cpp ${OGEN_VENDOR}/imgui/imgui_widgets.cpp
    ${OGEN_VENDOR}/imgui/backends/imgui_impl_glfw.cpp ${OGEN_VENDOR}/imgui/backends/imgui_impl_opengl3.cpp
    ${OGEN_VENDOR}/imguizmo/ImGuizmo.cpp)
target_include_directories(OgenImGui PUBLIC $<BUILD_INTERFACE:${OGEN_VENDOR}/imgui> $<BUILD_INTERFACE:${OGEN_VENDOR}/imguizmo> $<INSTALL_INTERFACE:include/imgui>)
target_include_directories(OgenImGui PRIVATE ${OGEN_VENDOR}/imgui/backends)
target_link_libraries(OgenImGui PRIVATE ogen_glfw)
if(MSVC)
    target_compile_options(OgenImGui PRIVATE /W0 /utf-8)
    target_compile_definitions(OgenImGui PRIVATE IMGUI_DEFINE_MATH_OPERATORS)
else()
    target_compile_options(OgenImGui PRIVATE -w)
    target_compile_definitions(OgenImGui PRIVATE IMGUI_DEFINE_MATH_OPERATORS)
endif()

# Lua 5.4 (C sources; the interpreter / compiler mains are not part of the library).
file(GLOB OGEN_LUA_SOURCES ${OGEN_VENDOR}/lua/src/*.c)
list(FILTER OGEN_LUA_SOURCES EXCLUDE REGEX "/(lua|luac)\\.c$")
add_library(OgenLua STATIC ${OGEN_LUA_SOURCES})
target_include_directories(OgenLua PRIVATE ${OGEN_VENDOR}/lua/src)   # engine-private (Lua headers are not part of the SDK)
set_target_properties(OgenLua PROPERTIES LINKER_LANGUAGE C)
if(MSVC)
    target_compile_options(OgenLua PRIVATE /W0)
    target_compile_definitions(OgenLua PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(OgenLua PRIVATE -w)
    if(APPLE)
        target_compile_definitions(OgenLua PRIVATE LUA_USE_MACOSX)
    elseif(UNIX)
        target_compile_definitions(OgenLua PRIVATE LUA_USE_LINUX)
    endif()
endif()

# ---------------------------------------------------------------------------------------------
# OgenCore
# ---------------------------------------------------------------------------------------------
file(GLOB_RECURSE OGEN_ENGINE_SOURCES CONFIGURE_DEPENDS
    ${OGEN_ROOT}/engine/src/*.cpp ${OGEN_ROOT}/engine/src/*.h ${OGEN_ROOT}/engine/include/*.h)
list(FILTER OGEN_ENGINE_SOURCES EXCLUDE REGEX "/engine/src/cad/|/include/Ogen/Cad/")   # OgenCad (below)
if(OGEN_PHYSICS_BACKEND STREQUAL "PhysX")
    list(FILTER OGEN_ENGINE_SOURCES EXCLUDE REGEX "/physics/native/NativePhysics\\.cpp$")
else()
    list(FILTER OGEN_ENGINE_SOURCES EXCLUDE REGEX "/physics/physx/")
endif()
if(NOT OGEN_AUDIO_BACKEND STREQUAL "miniaudio")
    list(FILTER OGEN_ENGINE_SOURCES EXCLUDE REGEX "/audio/MiniaudioDevice\\.cpp$")
endif()

# Engine GLSL sources are embedded into the library at build time (no runtime shader paths).
file(GLOB OGEN_ENGINE_SHADERS CONFIGURE_DEPENDS ${OGEN_ROOT}/engine/shaders/*.glsl)
set(OGEN_GENERATED_DIR ${CMAKE_BINARY_DIR}/generated)
set(OGEN_EMBEDDED_SHADERS ${OGEN_GENERATED_DIR}/ogen/EmbeddedShaders.inc)
add_custom_command(
    OUTPUT ${OGEN_EMBEDDED_SHADERS}
    COMMAND ${CMAKE_COMMAND} -DSHADER_DIR=${OGEN_ROOT}/engine/shaders -DOUTPUT=${OGEN_EMBEDDED_SHADERS} -P ${OGEN_ROOT}/tools/embed_shaders.cmake
    DEPENDS ${OGEN_ENGINE_SHADERS} ${OGEN_ROOT}/tools/embed_shaders.cmake
    COMMENT "Embedding engine shaders"
    VERBATIM)

# Deprecated forwarding headers for code written before the rename: Phisiks/<path> includes
# Ogen/<path> and Ogen/PhisiksCompat.h (namespace Phisiks = Ogen, PHISIKS_VERSION_* macros).
file(GLOB_RECURSE OGEN_PUBLIC_HEADERS RELATIVE ${OGEN_ROOT}/engine/include/Ogen CONFIGURE_DEPENDS ${OGEN_ROOT}/engine/include/Ogen/*.h)
list(APPEND OGEN_PUBLIC_HEADERS Version.h)
foreach(header ${OGEN_PUBLIC_HEADERS})
    if(header STREQUAL "PhisiksCompat.h")
        continue()
    endif()
    file(CONFIGURE OUTPUT ${OGEN_GENERATED_DIR}/compat/Phisiks/${header} CONTENT
"#pragma once\n// Deprecated: PHISIKS was renamed OGEN in 1.1.0. Include \"Ogen/${header}\" instead.\n#include \"Ogen/${header}\"\n#include \"Ogen/PhisiksCompat.h\"\n" @ONLY)
endforeach()

# Public version header, generated from project(VERSION): Ogen/Version.h.
configure_file(${OGEN_ROOT}/engine/include/Ogen/Version.h.in ${OGEN_GENERATED_DIR}/include/Ogen/Version.h @ONLY)

add_library(OgenCore STATIC ${OGEN_ENGINE_SOURCES} ${OGEN_ENGINE_SHADERS} ${OGEN_EMBEDDED_SHADERS} ${OGEN_VENDOR}/glad/src/gl.c)
add_library(Ogen::Core ALIAS OgenCore)
source_group(TREE ${OGEN_ROOT}/engine PREFIX "engine" FILES ${OGEN_ENGINE_SOURCES} ${OGEN_ENGINE_SHADERS})

# Public API: engine headers + glm and EnTT (public headers/templates); Dear ImGui comes with OgenImGui.
target_include_directories(OgenCore PUBLIC
    $<BUILD_INTERFACE:${OGEN_ROOT}/engine/include>
    $<BUILD_INTERFACE:${OGEN_GENERATED_DIR}/include>
    $<BUILD_INTERFACE:${OGEN_GENERATED_DIR}/compat>
    $<BUILD_INTERFACE:${OGEN_VENDOR}/glm>
    $<BUILD_INTERFACE:${OGEN_VENDOR}/entt>
    $<INSTALL_INTERFACE:include>
    $<INSTALL_INTERFACE:include/entt>)
# Private: implementation headers and backends. Apps and tests cannot include these.
target_include_directories(OgenCore PRIVATE
    ${OGEN_ROOT}/engine/src
    ${OGEN_GENERATED_DIR}
    ${OGEN_VENDOR}/glad/include
    ${OGEN_VENDOR}/stb_image
    ${OGEN_VENDOR}/nlohmann
    ${OGEN_VENDOR}/miniaudio
    ${OGEN_VENDOR}/lua/src
    ${OGEN_VENDOR}/imgui/backends)
target_link_libraries(OgenCore PUBLIC OgenImGui Threads::Threads)
target_link_libraries(OgenCore PRIVATE ogen_glfw OgenLua ${CMAKE_DL_LIBS})
if(OGEN_PHYSICS_BACKEND STREQUAL "PhysX")
    target_link_libraries(OgenCore PRIVATE ogen_physx)
    target_compile_definitions(OgenCore PUBLIC OGEN_PHYSICS_PHYSX=1)
else()
    target_compile_definitions(OgenCore PUBLIC OGEN_PHYSICS_NATIVE=1)
endif()
if(OGEN_AUDIO_BACKEND STREQUAL "miniaudio")
    target_compile_definitions(OgenCore PRIVATE OGEN_AUDIO_MINIAUDIO=1)
endif()

if(MSVC)
    target_compile_definitions(OgenCore PUBLIC NOMINMAX _CRT_SECURE_NO_WARNINGS)
    target_compile_options(OgenCore PUBLIC /utf-8 /bigobj /Zc:__cplusplus)
    target_compile_options(OgenCore PRIVATE /MP /W3)
    target_link_libraries(OgenCore PUBLIC dbghelp ole32 psapi)
else()
    target_compile_options(OgenCore PRIVATE -Wall)
    if(UNIX AND NOT APPLE)
        target_link_libraries(OgenCore PUBLIC m)
    endif()
    if(APPLE)
        target_link_libraries(OgenCore PUBLIC "-framework CoreFoundation" "-framework CoreAudio" "-framework AudioToolbox")
        target_compile_definitions(OgenCore PUBLIC GL_SILENCE_DEPRECATION)
    endif()
endif()

# ---------------------------------------------------------------------------------------------
# OgenCad: sketches, constraint solver, parametric documents and the geometry kernel interface
# (engine/include/Ogen/Cad). A shared library so Open CASCADE (LGPL-2.1 + exception) stays
# private to it and is linked dynamically. Independent of OgenCore (glm only).
#   OGEN_CAD_KERNEL=OCCT (default when found) | None (sketches / documents only, no solids)
#   OGEN_OCCT_DIR: an OCCT install (tools/build_occt.py installs into vendor/occt)
# ---------------------------------------------------------------------------------------------
set(OGEN_OCCT_DIR ${OGEN_VENDOR}/occt CACHE PATH "Open CASCADE install prefix (tools/build_occt.py)")
set(OGEN_CAD_KERNEL "Auto" CACHE STRING "CAD geometry kernel: Auto, OCCT or None")
set_property(CACHE OGEN_CAD_KERNEL PROPERTY STRINGS Auto OCCT None)
set(OGEN_OCCT_TOOLKITS TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep TKGeomAlgo TKTopAlgo TKPrim TKBO TKBool
    TKFillet TKOffset TKShHealing TKMesh TKXSBase TKDE TKDESTEP TKDEIGES TKDESTL)
set(OGEN_CAD_HAS_OCCT OFF)
if(NOT OGEN_CAD_KERNEL STREQUAL "None")
    find_package(OpenCASCADE CONFIG QUIET PATHS ${OGEN_OCCT_DIR} ${OGEN_OCCT_DIR}/lib/cmake/opencascade NO_DEFAULT_PATH)
    if(NOT OpenCASCADE_FOUND)
        find_package(OpenCASCADE CONFIG QUIET NO_CMAKE_PACKAGE_REGISTRY NO_CMAKE_SYSTEM_PACKAGE_REGISTRY)
    endif()
    if(OpenCASCADE_FOUND AND OpenCASCADE_VERSION VERSION_GREATER_EQUAL 7.8)
        set(OGEN_CAD_HAS_OCCT ON)
    elseif(OGEN_CAD_KERNEL STREQUAL "OCCT")
        message(FATAL_ERROR "OGEN_CAD_KERNEL=OCCT but Open CASCADE >= 7.8 was not found (run: python tools/build_occt.py)")
    endif()
endif()
set(OGEN_CAD_KERNEL_NAME None)
if(OGEN_CAD_HAS_OCCT)
    set(OGEN_CAD_KERNEL_NAME OCCT)
    message(STATUS "OGEN: CAD kernel Open CASCADE ${OpenCASCADE_VERSION} (${OpenCASCADE_DIR})")
else()
    message(WARNING "OGEN: no CAD geometry kernel (Open CASCADE not found): CAD sketches and documents work, solids do not. Run tools/build_occt.py")
endif()

file(GLOB OGEN_CAD_SOURCES CONFIGURE_DEPENDS ${OGEN_ROOT}/engine/src/cad/*.cpp ${OGEN_ROOT}/engine/src/cad/*.h ${OGEN_ROOT}/engine/include/Ogen/Cad/*.h)
add_library(OgenCad SHARED ${OGEN_CAD_SOURCES})
add_library(Ogen::Cad ALIAS OgenCad)
source_group(TREE ${OGEN_ROOT}/engine PREFIX "engine" FILES ${OGEN_CAD_SOURCES})
target_compile_features(OgenCad PUBLIC cxx_std_20)
target_compile_definitions(OgenCad PRIVATE OGEN_CAD_BUILD)
target_include_directories(OgenCad PUBLIC
    $<BUILD_INTERFACE:${OGEN_ROOT}/engine/include>
    $<BUILD_INTERFACE:${OGEN_VENDOR}/glm>
    $<INSTALL_INTERFACE:include>)
target_include_directories(OgenCad PRIVATE ${OGEN_ROOT}/engine/src/cad ${OGEN_VENDOR}/nlohmann)
set_target_properties(OgenCad PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
set(OGEN_OCCT_RUNTIME "")              # shared libraries to ship next to the programs
if(OGEN_CAD_HAS_OCCT)
    target_compile_definitions(OgenCad PRIVATE OGEN_CAD_HAS_OCCT=1)
    target_include_directories(OgenCad SYSTEM PRIVATE ${OpenCASCADE_INCLUDE_DIR})
    target_link_libraries(OgenCad PRIVATE ${OGEN_OCCT_TOOLKITS})
    foreach(tk ${OpenCASCADE_LIBRARIES})
        if(TARGET ${tk})
            get_target_property(loc ${tk} IMPORTED_LOCATION_RELEASE)
            if(NOT loc)
                get_target_property(loc ${tk} IMPORTED_LOCATION)
            endif()
            if(loc AND EXISTS ${loc})
                list(APPEND OGEN_OCCT_RUNTIME ${loc})
            endif()
        endif()
    endforeach()
    if(WIN32)
        list(APPEND OGEN_RUNTIME_DLLS ${OGEN_OCCT_RUNTIME})
    else()
        # Linux / macOS: the OCCT libraries (by their soname) go next to OgenCad, which finds
        # them through its $ORIGIN / @loader_path rpath; release packages ship them the same way.
        set(OGEN_OCCT_SONAMES "")
        foreach(tk ${OpenCASCADE_LIBRARIES})
            if(TARGET ${tk})
                list(APPEND OGEN_OCCT_SONAMES $<TARGET_SONAME_FILE:${tk}>)
            endif()
        endforeach()
        add_custom_command(TARGET OgenCad POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different ${OGEN_OCCT_SONAMES} $<TARGET_FILE_DIR:OgenCad>
            COMMENT "Copying Open CASCADE libraries next to OgenCad" VERBATIM)
    endif()
endif()
if(MSVC)
    target_compile_options(OgenCad PRIVATE /MP /W3 /utf-8 /bigobj /Zc:__cplusplus)
    target_compile_definitions(OgenCad PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(OgenCad PRIVATE -Wall)
endif()

function(ogen_output target)
    if(CMAKE_CONFIGURATION_TYPES)
        foreach(cfg Debug Release RelWithDebInfo)
            string(TOUPPER ${cfg} CFG)
            set_target_properties(${target} PROPERTIES RUNTIME_OUTPUT_DIRECTORY_${CFG} ${OGEN_OUTPUT_DIR}/${cfg})
        endforeach()
    else()
        set_target_properties(${target} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${OGEN_OUTPUT_DIR}/${CMAKE_BUILD_TYPE}
                                                   LIBRARY_OUTPUT_DIRECTORY ${OGEN_OUTPUT_DIR}/${CMAKE_BUILD_TYPE})
    endif()
    if(APPLE)
        set_target_properties(${target} PROPERTIES BUILD_RPATH "@loader_path" INSTALL_RPATH "@loader_path")
    elseif(UNIX)
        set_target_properties(${target} PROPERTIES BUILD_RPATH "$ORIGIN" INSTALL_RPATH "$ORIGIN")
    endif()
endfunction()
ogen_output(OgenCad)

function(ogen_executable target)
    target_link_libraries(${target} PRIVATE OgenCore)
    ogen_output(${target})
    set_target_properties(${target} PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY ${OGEN_ROOT})
    foreach(dll ${OGEN_RUNTIME_DLLS})
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different ${dll} $<TARGET_FILE_DIR:${target}>)
    endforeach()
endfunction()

# ---------------------------------------------------------------------------------------------
# Showcases (examples/): OgenShowcase = the shared framework (examples/common) + the four hero demo
# scenes; one executable per demo (examples/NN_name/main.cpp). The runtime tests and the CAD
# workspaces of the example projects (CAD ink post pass) link the library too.
# ---------------------------------------------------------------------------------------------
file(GLOB OGEN_SHOWCASE_SOURCES CONFIGURE_DEPENDS
    ${OGEN_ROOT}/examples/common/*.cpp ${OGEN_ROOT}/examples/common/*.h
    ${OGEN_ROOT}/examples/0*/*.cpp ${OGEN_ROOT}/examples/0*/*.h)
list(FILTER OGEN_SHOWCASE_SOURCES EXCLUDE REGEX "/main\\.cpp$")
add_library(OgenShowcase STATIC ${OGEN_SHOWCASE_SOURCES})
target_include_directories(OgenShowcase PUBLIC ${OGEN_ROOT}/examples/common)
target_link_libraries(OgenShowcase PUBLIC OgenCore)
source_group(TREE ${OGEN_ROOT} FILES ${OGEN_SHOWCASE_SOURCES})
set(OGEN_SHOWCASES
    Showcase01_RoboticArm:01_robotics_6dof_arm
    Showcase02_PoolFluid:02_vfx_pool_fluid
    Showcase03_BlackHole:03_science_black_hole
    Showcase04_TurbineCad:04_cad_turbine_cutaway)
foreach(entry ${OGEN_SHOWCASES})
    string(REPLACE ":" ";" parts ${entry})
    list(GET parts 0 target)
    list(GET parts 1 dir)
    add_executable(${target} ${OGEN_ROOT}/examples/${dir}/main.cpp)
    target_link_libraries(${target} PRIVATE OgenShowcase)
    ogen_executable(${target})
    set_target_properties(${target} PROPERTIES FOLDER Showcases)
endforeach()

# ---------------------------------------------------------------------------------------------
# Editor: OgenEditor (library) + OGEN (the editor executable)
# ---------------------------------------------------------------------------------------------
file(GLOB OGEN_EDITOR_SOURCES CONFIGURE_DEPENDS ${OGEN_ROOT}/apps/editor/src/*.cpp ${OGEN_ROOT}/apps/editor/src/*.h)
list(FILTER OGEN_EDITOR_SOURCES EXCLUDE REGEX "/Main\\.cpp$")
add_library(OgenEditor STATIC ${OGEN_EDITOR_SOURCES})
add_library(Ogen::Editor ALIAS OgenEditor)
target_include_directories(OgenEditor PUBLIC $<BUILD_INTERFACE:${OGEN_ROOT}/apps/editor/src> $<INSTALL_INTERFACE:include/OgenEditor>)
target_link_libraries(OgenEditor PUBLIC OgenCore OgenCad)   # CAD parts (EditorCad.cpp)
source_group(TREE ${OGEN_ROOT} FILES ${OGEN_EDITOR_SOURCES})

# PAI, the OGEN Agent Interface (apps/pai): JSON-RPC over stdio for external tools; nlohmann/json
# (header-only) is private to its sources.
file(GLOB OGEN_PAI_SOURCES CONFIGURE_DEPENDS ${OGEN_ROOT}/apps/pai/src/*.cpp ${OGEN_ROOT}/apps/pai/src/*.h)
add_library(OgenPAI STATIC ${OGEN_PAI_SOURCES})
add_library(Ogen::PAI ALIAS OgenPAI)
target_include_directories(OgenPAI PUBLIC $<BUILD_INTERFACE:${OGEN_ROOT}/apps/pai/src> $<INSTALL_INTERFACE:include/OgenPAI>)
target_include_directories(OgenPAI PRIVATE ${OGEN_VENDOR}/nlohmann)
target_link_libraries(OgenPAI PUBLIC OgenEditor)
source_group(TREE ${OGEN_ROOT} FILES ${OGEN_PAI_SOURCES})

add_executable(Ogen ${OGEN_ROOT}/apps/editor/src/Main.cpp)
target_link_libraries(Ogen PRIVATE OgenEditor OgenPAI)
ogen_executable(Ogen)

# ---------------------------------------------------------------------------------------------
# Samples (examples/samples): the engine sample scenes (library OgenSampleScenes) and the
# OgenSamples executable (the scenes inside the editor with a sample browser).
# ---------------------------------------------------------------------------------------------
file(GLOB OGEN_SAMPLE_SOURCES CONFIGURE_DEPENDS ${OGEN_ROOT}/examples/samples/src/*.cpp ${OGEN_ROOT}/examples/samples/src/*.h)
list(FILTER OGEN_SAMPLE_SOURCES EXCLUDE REGEX "/main\\.cpp$")
add_library(OgenSampleScenes STATIC ${OGEN_SAMPLE_SOURCES})
target_include_directories(OgenSampleScenes PUBLIC ${OGEN_ROOT}/examples/samples/src)
target_link_libraries(OgenSampleScenes PUBLIC OgenEditor)
source_group(TREE ${OGEN_ROOT} FILES ${OGEN_SAMPLE_SOURCES})
add_executable(OgenSamples ${OGEN_ROOT}/examples/samples/src/main.cpp)
target_link_libraries(OgenSamples PRIVATE OgenSampleScenes)
ogen_executable(OgenSamples)
set_target_properties(OgenSamples PROPERTIES FOLDER Examples)

# CEA Kinematics build-and-showcase director (examples/cea_kinematics; opt-in, not installed)
option(OGEN_BUILD_CEA_KINEMATICS "Build the CEA Kinematics video director (examples/cea_kinematics)" OFF)
if(OGEN_BUILD_CEA_KINEMATICS)
    include(${OGEN_ROOT}/examples/cea_kinematics/cea.cmake)
endif()

# ---------------------------------------------------------------------------------------------
# Runtime verification harness (tests/runtime): the editor, the samples and the showcases in the
# real application loop.
# ---------------------------------------------------------------------------------------------
file(GLOB OGEN_RUNTIME_TEST_SOURCES CONFIGURE_DEPENDS ${OGEN_ROOT}/tests/runtime/*.cpp ${OGEN_ROOT}/tests/runtime/*.h)
add_executable(OgenRuntimeTests ${OGEN_RUNTIME_TEST_SOURCES})
target_include_directories(OgenRuntimeTests PRIVATE ${OGEN_ROOT}/tests/runtime)
target_link_libraries(OgenRuntimeTests PRIVATE OgenSampleScenes OgenShowcase)
ogen_executable(OgenRuntimeTests)
source_group(TREE ${OGEN_ROOT} FILES ${OGEN_RUNTIME_TEST_SOURCES})

# ---------------------------------------------------------------------------------------------
# Layering + brand check (strict, runs before the engine builds): apps/, examples/ and
# tests/runtime use only the public engine API, and no project file references names of the code
# base OGEN replaced.
# ---------------------------------------------------------------------------------------------
add_custom_target(check_layering ALL
    COMMAND ${CMAKE_COMMAND} -DOGEN_ROOT=${OGEN_ROOT} -P ${OGEN_ROOT}/tools/check_layering.cmake
    COMMENT "Checking engine/app layering"
    VERBATIM)
add_dependencies(OgenCore check_layering)

# ---------------------------------------------------------------------------------------------
# Tools
# ---------------------------------------------------------------------------------------------
# assetgen: regenerates the CC0 sample assets in assets/ (deterministic; outputs are committed).
add_executable(assetgen ${OGEN_ROOT}/tools/assetgen/assetgen.cpp ${OGEN_ROOT}/tools/assetgen/HeroMeshes.cpp
    ${OGEN_ROOT}/tools/assetgen/MeshKit.h)
target_include_directories(assetgen PRIVATE ${OGEN_VENDOR}/stb_image ${OGEN_VENDOR}/glm)
ogen_output(assetgen)

# glprobe: checks whether the current GPU/driver meets the renderer's requirements.
add_executable(glprobe ${OGEN_ROOT}/tools/glprobe/glprobe.cpp ${OGEN_VENDOR}/glad/src/gl.c)
target_include_directories(glprobe PRIVATE ${OGEN_VENDOR}/glad/include)
target_link_libraries(glprobe PRIVATE ogen_glfw)
ogen_output(glprobe)

# stacksample: symbolized stack sampler for diagnosing hangs without a debugger (Windows).
if(WIN32)
    add_executable(stacksample ${OGEN_ROOT}/tools/stacksample/stacksample.cpp)
    target_link_libraries(stacksample PRIVATE dbghelp)
    ogen_output(stacksample)
endif()

# ---------------------------------------------------------------------------------------------
# Tests (ctest --preset <preset>, or ctest -C Release --test-dir Build/vs2026)
# ---------------------------------------------------------------------------------------------
enable_testing()
file(GLOB OGEN_UNIT_TEST_SOURCES CONFIGURE_DEPENDS ${OGEN_ROOT}/tests/unit/*.cpp ${OGEN_ROOT}/tests/unit/*.h)
add_executable(OgenUnitTests ${OGEN_UNIT_TEST_SOURCES})
# White-box access to engine-private headers (e.g. presentation backend interfaces for recording fakes).
target_include_directories(OgenUnitTests PRIVATE ${OGEN_ROOT}/engine/src)
ogen_executable(OgenUnitTests)
target_link_libraries(OgenUnitTests PRIVATE OgenShowcase OgenCad)   # demo kinematics / solvers (examples/), CAD
target_include_directories(OgenUnitTests PRIVATE ${OGEN_ROOT}/examples)
# Expected version for the Version.h test, straight from project(VERSION).
target_compile_definitions(OgenUnitTests PRIVATE OGEN_EXPECTED_MAJOR=${PROJECT_VERSION_MAJOR} OGEN_EXPECTED_MINOR=${PROJECT_VERSION_MINOR}
                           OGEN_EXPECTED_PATCH=${PROJECT_VERSION_PATCH} OGEN_EXPECTED_STRING="${PROJECT_VERSION}")

add_test(NAME OgenUnitTests COMMAND OgenUnitTests WORKING_DIRECTORY ${OGEN_ROOT})
add_test(NAME Layering COMMAND ${CMAKE_COMMAND} -DOGEN_ROOT=${OGEN_ROOT} -P ${OGEN_ROOT}/tools/check_layering.cmake)
# Deterministic simulation: two headless runs must export byte-identical data; a hidden-window
# run must export PNG frames (skipped with -DSKIP_RENDER=ON where no display is available).
option(OGEN_TEST_SKIP_RENDER "Skip the rendered part of the DeterministicReplay test (no display)" OFF)
add_test(NAME DeterministicReplay
    COMMAND ${CMAKE_COMMAND} -DLAB=$<TARGET_FILE:OgenSamples> -DWORK=${CMAKE_BINARY_DIR}/replay_test
            -DSKIP_RENDER=${OGEN_TEST_SKIP_RENDER}
            -P ${OGEN_ROOT}/tools/test_deterministic_replay.cmake
    WORKING_DIRECTORY ${OGEN_ROOT})

# Showcases: each executable runs its own runtime verification in a hidden window (--quick: no
# frame-budget measurement, which depends on the GPU; run without --quick for the 60 FPS gate).
# They need an OpenGL context, so they are skipped with -DOGEN_TEST_SKIP_RENDER=ON (CI runners).
if(NOT OGEN_TEST_SKIP_RENDER)
foreach(entry ${OGEN_SHOWCASES})
    string(REPLACE ":" ";" parts ${entry})
    list(GET parts 0 target)
    add_test(NAME ${target} COMMAND ${target} --autotest --quick --hidden --run-dir ${CMAKE_BINARY_DIR}/showcase_runs/${target}
             WORKING_DIRECTORY ${OGEN_ROOT})
endforeach()
# The runtime verification harness on both feature tiers (editor, samples, showcases; exit code =
# failed checks). It needs a window with an OpenGL context.
add_test(NAME RuntimeTests COMMAND OgenRuntimeTests --autotest --hidden --run-dir ${CMAKE_BINARY_DIR}/runtime_tests/gl46 WORKING_DIRECTORY ${OGEN_ROOT})
add_test(NAME RuntimeTestsGL41 COMMAND OgenRuntimeTests --autotest --gl41 --hidden --run-dir ${CMAKE_BINARY_DIR}/runtime_tests/gl41 WORKING_DIRECTORY ${OGEN_ROOT})
set_tests_properties(RuntimeTests RuntimeTestsGL41 PROPERTIES TIMEOUT 1200 RUN_SERIAL TRUE)
# PAI: the example client drives the editor over stdio (protocol, permissions, unsafe requests,
# undo, edit / play). Needs Python 3 and a window with an OpenGL context.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(NAME PaiProtocol COMMAND ${Python3_EXECUTABLE} ${OGEN_ROOT}/examples/pai_client/pai_client.py --check --exe $<TARGET_FILE:Ogen>
             WORKING_DIRECTORY ${OGEN_ROOT})
    set_tests_properties(PaiProtocol PROPERTIES TIMEOUT 300 RUN_SERIAL TRUE)
endif()
endif()

# ---------------------------------------------------------------------------------------------
# Install + package: a self-contained, portable release folder (no build tools needed to run).
#   cmake --install Build/vs2026 --config Release --prefix <dir>
#   cpack --config Build/vs2026/CPackConfig.cmake -C Release      -> dist/OGEN-<version>-win64[-physx].zip
# Layout (everything flat next to the executables; assets resolve relative to the executable):
#   OGEN (editor), OgenSamples, Showcase01_RoboticArm .. Showcase04_TurbineCad,
#   glprobe
#   *.dll / runtime libraries (PhysX on Windows when that backend is built, the MSVC runtime)
#   assets/   meshes, textures, models, audio, post-pass shaders (assets/shaders), Lua (assets/scripts)
#   shaders/  the engine GLSL sources (embedded in the executables; used by --hot-reload)
#   THIRD_PARTY_LICENSES/ (vendor/licenses), LICENSE, THIRD_PARTY_NOTICES.md, README.md, KNOWN_ISSUES.md, QUICKSTART.txt
# ---------------------------------------------------------------------------------------------
set(CMAKE_INSTALL_DEFAULT_COMPONENT_NAME runtime)   # the application package; the SDK is component "sdk"
set(OGEN_PACKAGE_TARGETS Ogen OgenSamples glprobe)
foreach(entry ${OGEN_SHOWCASES})
    string(REPLACE ":" ";" parts ${entry})
    list(GET parts 0 target)
    list(APPEND OGEN_PACKAGE_TARGETS ${target})
endforeach()
install(TARGETS ${OGEN_PACKAGE_TARGETS} RUNTIME DESTINATION .)
# OgenCad (shared) and the Open CASCADE libraries it uses, next to the programs.
install(TARGETS OgenCad RUNTIME DESTINATION . LIBRARY DESTINATION .)
if(OGEN_CAD_HAS_OCCT)
    if(WIN32)
        install(FILES ${OGEN_OCCT_RUNTIME} DESTINATION .)
    else()
        install(FILES ${OGEN_OCCT_SONAMES} DESTINATION .)
    endif()
    install(FILES ${OGEN_OCCT_DIR}/LICENSE_LGPL_21.txt ${OGEN_OCCT_DIR}/OCCT_LGPL_EXCEPTION.txt DESTINATION THIRD_PARTY_LICENSES/OpenCASCADE OPTIONAL)
endif()
if(OGEN_RUNTIME_DLLS)
    install(FILES ${OGEN_RUNTIME_DLLS} DESTINATION .)                      # vendored PhysX DLLs
endif()
if(WIN32)
    # Imported shared libraries (e.g. a vcpkg PhysX), if any.
    install(FILES $<TARGET_RUNTIME_DLLS:Ogen> DESTINATION . OPTIONAL)
    # The MSVC C/C++ runtime, app-local (no Visual C++ Redistributable install needed).
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION .)
    set(CMAKE_INSTALL_UCRT_LIBRARIES OFF)                                      # UCRT ships with Windows 10+
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_COMPONENT runtime)
    include(InstallRequiredSystemLibraries)
endif()
# Executables find shared libraries placed next to them (none are needed by default).
if(APPLE)
    set_target_properties(${OGEN_PACKAGE_TARGETS} PROPERTIES INSTALL_RPATH "@executable_path")
elseif(UNIX)
    set_target_properties(${OGEN_PACKAGE_TARGETS} PROPERTIES INSTALL_RPATH "$ORIGIN")
endif()
install(DIRECTORY ${OGEN_ROOT}/assets/ DESTINATION assets)
install(DIRECTORY ${OGEN_ROOT}/engine/shaders/ DESTINATION shaders FILES_MATCHING PATTERN "*.glsl")
# Licence texts of the third-party code compiled into the programs (tools/fetch_deps.py collects them).
if(EXISTS ${OGEN_VENDOR}/licenses)
    install(DIRECTORY ${OGEN_VENDOR}/licenses/ DESTINATION THIRD_PARTY_LICENSES)
else()
    message(WARNING "vendor/licenses is missing: run 'python tools/fetch_deps.py' so release packages include the third-party licence texts")
endif()
# Provenance file (see "Build provenance" above), written at configure time.
set(OGEN_BUILD_INFO ${CMAKE_BINARY_DIR}/BUILD_INFO.txt)
file(WRITE ${OGEN_BUILD_INFO}
"OGEN ${PROJECT_VERSION}
commit:        ${OGEN_GIT_COMMIT}
built by:      ${OGEN_BUILD_ORIGIN}
system:        ${CMAKE_SYSTEM_NAME} ${CMAKE_SYSTEM_PROCESSOR}
compiler:      ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}
generator:     ${CMAKE_GENERATOR}
cmake:         ${CMAKE_VERSION}
toolchain:     ${OGEN_TOOLCHAIN_STATUS}
physics:       ${OGEN_PHYSICS_BACKEND}
audio:         ${OGEN_AUDIO_BACKEND}
")
if(OGEN_PREVIEW_TOOLCHAIN_REASONS AND NOT OGEN_ALLOW_PREVIEW_TOOLCHAIN)
    install(CODE "message(FATAL_ERROR \"OGEN: packaging is blocked: pre-release toolchain (${OGEN_PREVIEW_TEXT}). Build release packages with a released Visual Studio / CMake, or configure with -DOGEN_ALLOW_PREVIEW_TOOLCHAIN=ON for a local, unpublishable test package.\")")
endif()
install(FILES ${OGEN_BUILD_INFO} DESTINATION .)
install(FILES ${OGEN_ROOT}/LICENSE ${OGEN_ROOT}/THIRD_PARTY_NOTICES.md ${OGEN_ROOT}/README.md ${OGEN_ROOT}/KNOWN_ISSUES.md
              ${OGEN_ROOT}/packaging/QUICKSTART.txt DESTINATION .)


# ---------------------------------------------------------------------------------------------
# SDK (install component "sdk", archive "...-sdk"): headers, static libraries and a CMake package.
#   find_package(OGEN 1.1 CONFIG REQUIRED)        # or find_package(OGEN ...)
#   target_link_libraries(MyApp PRIVATE Ogen::Core)      # engine
#   target_link_libraries(MyApp PRIVATE Ogen::Editor)    # + the editor (Editor.h, EditorApp.h)
# Layout: include/ (Ogen/, OgenEditor/, glm/, entt/, imgui/), lib/ (static libraries, plus the
# vendored GLFW / PhysX import libraries on Windows), bin/ (PhysX DLLs), lib/cmake/ogen/,
# share/ogen/ (licences, SDK guide). Release configuration (MSVC: /MD runtime).
# ---------------------------------------------------------------------------------------------
option(OGEN_INSTALL_SDK "Install the SDK (headers, libraries, CMake package) as component 'sdk'" ON)
if(OGEN_INSTALL_SDK)
    include(CMakePackageConfigHelpers)
    set_target_properties(OgenCore PROPERTIES EXPORT_NAME Core)
    set_target_properties(OgenEditor PROPERTIES EXPORT_NAME Editor)
    set_target_properties(OgenPAI PROPERTIES EXPORT_NAME PAI)
    set_target_properties(OgenImGui PROPERTIES EXPORT_NAME ImGui)
    set_target_properties(OgenLua PROPERTIES EXPORT_NAME Lua)
    set_target_properties(ogen_glfw PROPERTIES EXPORT_NAME GlfwDependency)
    set_target_properties(OgenCad PROPERTIES EXPORT_NAME Cad)
    set(OGEN_SDK_TARGETS OgenCore OgenCad OgenEditor OgenPAI OgenImGui OgenLua ogen_glfw)
    if(OGEN_CAD_HAS_OCCT)   # the kernel's shared libraries, beside OgenCad (bin/ on Windows, lib/ elsewhere)
        if(WIN32)
            install(FILES ${OGEN_OCCT_RUNTIME} DESTINATION bin COMPONENT sdk)
        else()
            install(FILES ${OGEN_OCCT_SONAMES} DESTINATION lib COMPONENT sdk)
        endif()
        install(FILES ${OGEN_OCCT_DIR}/LICENSE_LGPL_21.txt ${OGEN_OCCT_DIR}/OCCT_LGPL_EXCEPTION.txt DESTINATION share/ogen/THIRD_PARTY_LICENSES/OpenCASCADE COMPONENT sdk OPTIONAL)
    endif()
    if(TARGET ogen_physx)
        set_target_properties(ogen_physx PROPERTIES EXPORT_NAME PhysXDependency)
        list(APPEND OGEN_SDK_TARGETS ogen_physx)
    endif()
    if(OGEN_GLFW_FETCHED)
        list(APPEND OGEN_SDK_TARGETS glfw)   # the static GLFW built from source
    endif()
    if(OGEN_PREVIEW_TOOLCHAIN_REASONS AND NOT OGEN_ALLOW_PREVIEW_TOOLCHAIN)
        install(CODE "if(NOT DEFINED ENV{OGEN_LOCAL_INSTALL} AND NOT DEFINED ENV{PHISIKS_LOCAL_INSTALL})\n message(FATAL_ERROR \"OGEN: SDK packaging is blocked: pre-release toolchain (${OGEN_PREVIEW_TEXT}). Set the environment variable OGEN_LOCAL_INSTALL=1 for a local test install.\")\n endif()" COMPONENT sdk)
    endif()
    install(TARGETS ${OGEN_SDK_TARGETS} EXPORT OgenTargets COMPONENT sdk
            ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    if(OGEN_SDK_EXTRA_LIBS)
        install(FILES ${OGEN_SDK_EXTRA_LIBS} DESTINATION lib COMPONENT sdk)
    endif()
    if(OGEN_RUNTIME_DLLS)
        install(FILES ${OGEN_RUNTIME_DLLS} DESTINATION bin COMPONENT sdk)
    endif()
    install(DIRECTORY ${OGEN_ROOT}/engine/include/Ogen DESTINATION include COMPONENT sdk FILES_MATCHING PATTERN "*.h")
    install(FILES ${OGEN_GENERATED_DIR}/include/Ogen/Version.h DESTINATION include/Ogen COMPONENT sdk)
    install(DIRECTORY ${OGEN_GENERATED_DIR}/compat/Phisiks DESTINATION include COMPONENT sdk)   # deprecated forwarding headers
    install(DIRECTORY ${OGEN_VENDOR}/glm/glm DESTINATION include COMPONENT sdk FILES_MATCHING PATTERN "*.hpp" PATTERN "*.inl" PATTERN "*.h")
    install(DIRECTORY ${OGEN_VENDOR}/entt/ DESTINATION include/entt COMPONENT sdk FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")   # EnTT headers include config/*.h
    install(FILES ${OGEN_VENDOR}/imgui/imgui.h ${OGEN_VENDOR}/imgui/imconfig.h ${OGEN_VENDOR}/imgui/imgui_internal.h
                  ${OGEN_VENDOR}/imgui/imstb_rectpack.h ${OGEN_VENDOR}/imgui/imstb_textedit.h ${OGEN_VENDOR}/imgui/imstb_truetype.h
                  ${OGEN_VENDOR}/imguizmo/ImGuizmo.h DESTINATION include/imgui COMPONENT sdk)
    install(FILES ${OGEN_ROOT}/apps/editor/src/Editor.h ${OGEN_ROOT}/apps/editor/src/EditorApp.h DESTINATION include/OgenEditor COMPONENT sdk)
    install(FILES ${OGEN_ROOT}/apps/pai/src/Pai.h DESTINATION include/OgenPAI COMPONENT sdk)
    install(EXPORT OgenTargets NAMESPACE Ogen:: DESTINATION lib/cmake/ogen FILE ogen-targets.cmake COMPONENT sdk)
    configure_package_config_file(${OGEN_ROOT}/cmake/ogen-config.cmake.in ${CMAKE_BINARY_DIR}/sdk/ogen-config.cmake
                                  INSTALL_DESTINATION lib/cmake/ogen)
    write_basic_package_version_file(${CMAKE_BINARY_DIR}/sdk/ogen-config-version.cmake VERSION ${PROJECT_VERSION} COMPATIBILITY SameMinorVersion)
    install(FILES ${CMAKE_BINARY_DIR}/sdk/ogen-config.cmake ${CMAKE_BINARY_DIR}/sdk/ogen-config-version.cmake DESTINATION lib/cmake/ogen COMPONENT sdk)
    # find_package(PHISIKS) (the pre-1.1 name) keeps working: it loads OGEN and adds Phisiks:: targets.
    configure_file(${OGEN_ROOT}/cmake/phisiks-compat-config.cmake.in ${CMAKE_BINARY_DIR}/sdk/phisiks-config.cmake @ONLY)
    write_basic_package_version_file(${CMAKE_BINARY_DIR}/sdk/phisiks-config-version.cmake VERSION ${PROJECT_VERSION} COMPATIBILITY SameMinorVersion)
    install(FILES ${CMAKE_BINARY_DIR}/sdk/phisiks-config.cmake ${CMAKE_BINARY_DIR}/sdk/phisiks-config-version.cmake DESTINATION lib/cmake/phisiks COMPONENT sdk)
    install(FILES ${OGEN_ROOT}/LICENSE ${OGEN_ROOT}/THIRD_PARTY_NOTICES.md ${OGEN_ROOT}/SDK.md ${OGEN_BUILD_INFO} DESTINATION share/ogen COMPONENT sdk)
    if(EXISTS ${OGEN_VENDOR}/licenses)
        install(DIRECTORY ${OGEN_VENDOR}/licenses/ DESTINATION share/ogen/THIRD_PARTY_LICENSES COMPONENT sdk)
    endif()
    install(DIRECTORY ${OGEN_ROOT}/examples/sdk_consumer/ DESTINATION share/ogen/examples/sdk_consumer COMPONENT sdk)
    # ctest: install the SDK into the build folder, copy the consumer example out of the source tree,
    # configure it against the installed package only, build and run it.
    add_test(NAME SdkConsumer COMMAND ${CMAKE_COMMAND}
        -DBUILD_DIR=${CMAKE_BINARY_DIR} -DCONFIG=$<CONFIG> -DWORK=${CMAKE_BINARY_DIR}/sdk_consumer_test
        -DSOURCE=${OGEN_ROOT}/examples/sdk_consumer -DGENERATOR=${CMAKE_GENERATOR} -DPLATFORM=${CMAKE_GENERATOR_PLATFORM}
        -DC_COMPILER=${CMAKE_C_COMPILER} -DCXX_COMPILER=${CMAKE_CXX_COMPILER}
        -P ${OGEN_ROOT}/tools/test_sdk_consumer.cmake)
    set_tests_properties(SdkConsumer PROPERTIES TIMEOUT 900)
endif()

if(WIN32 AND OGEN_PHYSICS_BACKEND STREQUAL "PhysX")
    set(OGEN_PACKAGE_SYSTEM win64-physx)   # distinct name: the CI / portable archive is native physics
    set(OGEN_PACKAGE_GENERATOR ZIP)
elseif(WIN32)
    set(OGEN_PACKAGE_SYSTEM win64)
    set(OGEN_PACKAGE_GENERATOR ZIP)
elseif(APPLE)
    set(OGEN_PACKAGE_SYSTEM macos-${CMAKE_SYSTEM_PROCESSOR})
    set(OGEN_PACKAGE_GENERATOR ZIP)
else()
    set(OGEN_PACKAGE_SYSTEM linux-${CMAKE_SYSTEM_PROCESSOR})
    set(OGEN_PACKAGE_GENERATOR TGZ)
endif()
set(CPACK_PACKAGE_NAME OGEN)
set(CPACK_PACKAGE_VENDOR "The OGEN authors")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "OGEN: a resource-aware 3D visualisation and simulation engine with an integrated editor (C++20, OpenGL)")
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_RESOURCE_FILE_LICENSE ${OGEN_ROOT}/LICENSE)
set(CPACK_GENERATOR ${OGEN_PACKAGE_GENERATOR})
if(OGEN_PREVIEW_TOOLCHAIN_REASONS)
    string(APPEND OGEN_PACKAGE_SYSTEM "-preview-toolchain")   # never a release name
endif()
set(CPACK_PACKAGE_FILE_NAME "OGEN-${PROJECT_VERSION}-${OGEN_PACKAGE_SYSTEM}")
set(CPACK_PACKAGE_DIRECTORY ${OGEN_ROOT}/dist)
set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY ON)                                       # one OGEN-<version>-<os>/ folder
set(CPACK_COMPONENT_INCLUDE_TOPLEVEL_DIRECTORY ON)                             # (component archives read this one)
set(CPACK_ARCHIVE_COMPONENT_INSTALL ON)                   # runtime archive + SDK archive
set(CPACK_COMPONENTS_ALL runtime sdk)
set(CPACK_ARCHIVE_RUNTIME_FILE_NAME "${CPACK_PACKAGE_FILE_NAME}")
set(CPACK_ARCHIVE_SDK_FILE_NAME "OGEN-${PROJECT_VERSION}-${OGEN_PACKAGE_SYSTEM}-sdk")
set(CPACK_STRIP_FILES ON)
# Windows installer (cpack -G NSIS -D CPACK_COMPONENTS_ALL=runtime, see release.yml): the same files
# as the runtime archive, installed to Program Files with Start menu shortcuts and an uninstaller.
set(CPACK_NSIS_DISPLAY_NAME "OGEN ${PROJECT_VERSION}")
set(CPACK_NSIS_PACKAGE_NAME "OGEN ${PROJECT_VERSION} (Open Geometry Engine)")
set(CPACK_PACKAGE_INSTALL_DIRECTORY "OGEN ${PROJECT_VERSION}")
set(CPACK_PACKAGE_INSTALL_REGISTRY_KEY "OGEN ${PROJECT_VERSION}")
set(CPACK_NSIS_EXECUTABLES_DIRECTORY ".")
set(CPACK_PACKAGE_EXECUTABLES "Ogen;OGEN Editor;OgenSamples;OGEN Samples")
set(CPACK_NSIS_INSTALLED_ICON_NAME "Ogen.exe")
set(CPACK_NSIS_MUI_FINISHPAGE_RUN "Ogen.exe")
set(CPACK_NSIS_ENABLE_UNINSTALL_BEFORE_INSTALL ON)
set(CPACK_NSIS_URL_INFO_ABOUT "https://github.com/seekumuran/OGEN")
include(CPack)
