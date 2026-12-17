# IXWebSocket (BSD-3-Clause, maintained): the WebSocket server used by cea-studio-server.
# Handshake, framing, masking and UTF-8 handling are the library's; none of it is hand-rolled.
# TLS and zlib are OFF: the server binds loopback only (see docs/UI_ARCHITECTURE.md).
include_guard(GLOBAL)
include(FetchContent)

set(_cea_ixws_sha256 c024334f8e45980836c67008979a884d6dcc5ef067dd2eb1fa7241f4c17ddc32)
_bb_dependency_url(_cea_ixws_url
  https://github.com/machinezone/IXWebSocket/archive/refs/tags/v11.4.6.tar.gz
  ${_cea_ixws_sha256} IXWebSocket-v11.4.6.tar.gz)

set(USE_TLS             OFF CACHE BOOL "" FORCE)
set(USE_ZLIB            OFF CACHE BOOL "" FORCE)
set(IXWEBSOCKET_INSTALL OFF CACHE BOOL "" FORCE)
set(BUILD_DEMO          OFF CACHE BOOL "" FORCE)

# The archive is pinned and hash-verified as before; the extracted source gets ONE deterministic, idempotent one-line patch (server connections
# must not use blocking sends: see patch_ixwebsocket.cmake and docs/DEPLOYMENT.md section 9). The patch refuses any other IXWebSocket version.
FetchContent_Declare(ixwebsocket
  URL      ${_cea_ixws_url}
  URL_HASH SHA256=${_cea_ixws_sha256}
  DOWNLOAD_EXTRACT_TIMESTAMP ON
  PATCH_COMMAND ${CMAKE_COMMAND} -P "${CMAKE_CURRENT_LIST_DIR}/patch_ixwebsocket.cmake"
  SYSTEM)
FetchContent_MakeAvailable(ixwebsocket)
