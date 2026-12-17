# Layering and brand check (cmake -P, strict: any violation fails the build).
#
# 1. Public engine headers (engine/include) include only the public API ("Ogen/..."), glm,
#    EnTT and the C++ standard library.
# 2. Apps (apps/) and the runtime test harness (tests/runtime) follow the same rule, plus their own
#    local headers ("Name.h").
# 3. Unit tests (tests/unit) may use engine-private headers (white-box), but no backend library
#    headers (OpenGL loader, GLFW, PhysX).
# 4. No project text file references the names of the code base OGEN was originally derived
#    from. The patterns are written as character classes so this file does not match itself.

set(violations 0)

function(ogen_report rel line)
    message(STATUS "layering: ${rel}: ${line}")
endfunction()

# Include rules -----------------------------------------------------------------------------------
function(ogen_check_includes dirs allow_local out_count)
    set(count 0)
    foreach(dir ${dirs})
        file(GLOB_RECURSE files "${OGEN_ROOT}/${dir}/*.h" "${OGEN_ROOT}/${dir}/*.hpp" "${OGEN_ROOT}/${dir}/*.cpp")
        foreach(f ${files})
            file(RELATIVE_PATH rel "${OGEN_ROOT}" "${f}")
            if(rel MATCHES "^apps/cea-kinematics/")
                continue()   # separate project (CloudCaisson extension) with its own dependencies; not part of the engine layering
            endif()
            file(STRINGS "${f}" lines REGEX "^[ \t]*#[ \t]*include")
            foreach(line ${lines})
                string(STRIP "${line}" line)
                set(ok FALSE)
                if(line MATCHES "#[ \t]*include[ \t]*\"Ogen/")
                    set(ok TRUE)                                   # public API
                elseif(allow_local AND line MATCHES "#[ \t]*include[ \t]*\"[A-Za-z0-9_]+\\.h\"")
                    set(ok TRUE)                                   # the app's own header
                elseif(line MATCHES "#[ \t]*include[ \t]*<glm/")
                    set(ok TRUE)
                elseif(line MATCHES "#[ \t]*include[ \t]*<entt\\.hpp>")
                    set(ok TRUE)
                elseif(allow_local AND line MATCHES "#[ \t]*include[ \t]*<(imgui|ImGuizmo)\\.h>")
                    set(ok TRUE)                                   # studio UI (Dear ImGui / ImGuizmo, linked with the engine)
                elseif(rel MATCHES "^apps/pai/src/.*\\.cpp$" AND line MATCHES "#[ \t]*include[ \t]*<json\\.hpp>")
                    set(ok TRUE)                                   # PAI: header-only nlohmann/json inside its sources (never in Pai.h)
                elseif(line MATCHES "#[ \t]*include[ \t]*<[a-z_0-9]+>")
                    set(ok TRUE)                                   # C++ standard library
                endif()
                if(NOT ok)
                    ogen_report("${rel}" "${line}")
                    math(EXPR count "${count} + 1")
                endif()
            endforeach()
        endforeach()
    endforeach()
    set(${out_count} ${count} PARENT_SCOPE)
endfunction()

ogen_check_includes("engine/include" FALSE public_violations)
ogen_check_includes("apps;examples;tests/runtime" TRUE app_violations)

set(unit_violations 0)
file(GLOB unit_files "${OGEN_ROOT}/tests/unit/*.cpp" "${OGEN_ROOT}/tests/unit/*.h")
foreach(f ${unit_files})
    file(RELATIVE_PATH rel "${OGEN_ROOT}" "${f}")
    file(STRINGS "${f}" lines REGEX "#[ \t]*include[ \t]*[<\"](glad/|GLFW/|Px|physx/|PxPhysics)")
    foreach(line ${lines})
        ogen_report("${rel}" "${line}")
        math(EXPR unit_violations "${unit_violations} + 1")
    endforeach()
endforeach()

# Brand check -------------------------------------------------------------------------------------
set(BRAND_REGEX "[Hh][Ee][Ll][Ll]2025|[Uu][Nn][Ll][Oo][Vv][Ee][Dd]|[Ll][Ee][Gg][Aa][Cc][Yy]|[Vv][Ee][Tt][Tt][Aa][Ii]|[Mm][Aa][Nn][Nn][Aa][Nn]|H[e]ll::|H[e]ll/")
set(brand_violations 0)
set(brand_files)
foreach(dir engine apps tests tools assets docs examples projects)
    file(GLOB_RECURSE found
        "${OGEN_ROOT}/${dir}/*.h" "${OGEN_ROOT}/${dir}/*.hpp" "${OGEN_ROOT}/${dir}/*.cpp" "${OGEN_ROOT}/${dir}/*.c"
        "${OGEN_ROOT}/${dir}/*.glsl" "${OGEN_ROOT}/${dir}/*.cmake" "${OGEN_ROOT}/${dir}/*.txt"
        "${OGEN_ROOT}/${dir}/*.md" "${OGEN_ROOT}/${dir}/*.json" "${OGEN_ROOT}/${dir}/*.obj")
    list(APPEND brand_files ${found})
endforeach()
foreach(name CMakeLists.txt CMakePresets.json README.md LICENSE THIRD_PARTY_NOTICES.md .gitignore)
    if(EXISTS "${OGEN_ROOT}/${name}")
        list(APPEND brand_files "${OGEN_ROOT}/${name}")
    endif()
endforeach()
foreach(f ${brand_files})
    file(RELATIVE_PATH rel "${OGEN_ROOT}" "${f}")
    file(STRINGS "${f}" lines REGEX "${BRAND_REGEX}")
    foreach(line ${lines})
        string(STRIP "${line}" line)
        ogen_report("${rel}" "${line}")
        math(EXPR brand_violations "${brand_violations} + 1")
    endforeach()
endforeach()

math(EXPR violations "${public_violations} + ${app_violations} + ${unit_violations} + ${brand_violations}")
if(violations GREATER 0)
    message(FATAL_ERROR "layering: ${violations} violation(s): public headers ${public_violations}, apps/runtime tests ${app_violations}, "
                        "unit tests ${unit_violations}, old-name references ${brand_violations}")
endif()
list(LENGTH brand_files scanned)
message(STATUS "layering: clean (public API, apps, tests; ${scanned} files free of old project names)")
