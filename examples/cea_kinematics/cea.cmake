# CEA Kinematics: piece-by-piece build and kinematics showcase of the CEA soil rover and mapping drone
# (examples/cea_kinematics). Opt-in: -DOGEN_BUILD_CEA_KINEMATICS=ON. Included from the root
# CMakeLists.txt after the editor and sample targets; nothing here is installed or packaged.
#
#   CeaKinematics   the video director (records the rover / drone / field clips)
#   cea_meshgen     regenerates assets/meshes/cea/*.obj (CC0, deterministic)
set(CEA_DIR ${OGEN_ROOT}/examples/cea_kinematics)

file(GLOB CEA_SOURCES CONFIGURE_DEPENDS ${CEA_DIR}/src/*.cpp ${CEA_DIR}/src/*.h)
add_library(CeaScenes STATIC ${CEA_SOURCES})
target_include_directories(CeaScenes PUBLIC ${CEA_DIR}/src)
target_link_libraries(CeaScenes PUBLIC OgenEditor)
set_target_properties(CeaScenes PROPERTIES FOLDER Examples)

add_executable(CeaKinematics ${CEA_DIR}/director/Main.cpp ${CEA_DIR}/director/Director.cpp ${CEA_DIR}/director/Director.h)
target_link_libraries(CeaKinematics PRIVATE CeaScenes)
target_compile_definitions(CeaKinematics PRIVATE CEA_ASSETS="${CEA_DIR}/assets" OGEN_ENGINE_ASSETS="${OGEN_ROOT}/assets")
ogen_executable(CeaKinematics)
set_target_properties(CeaKinematics PROPERTIES FOLDER Examples)

add_executable(cea_meshgen ${CEA_DIR}/tools/CeaMeshes.cpp)
target_include_directories(cea_meshgen PRIVATE ${OGEN_ROOT}/tools/assetgen ${CEA_DIR}/src ${OGEN_VENDOR}/glm)
ogen_output(cea_meshgen)
set_target_properties(cea_meshgen PROPERTIES FOLDER Examples)

if(MSVC)
    foreach(t CeaScenes CeaKinematics cea_meshgen)
        target_compile_options(${t} PRIVATE /utf-8 /W3 /MP)
        target_compile_definitions(${t} PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    endforeach()
endif()
