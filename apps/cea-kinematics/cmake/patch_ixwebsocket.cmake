# One-line patch to the pinned IXWebSocket 11.4.6 source, applied by FetchContent's PATCH_COMMAND (see CeaStudioDeps.cmake) with the IXWebSocket
# source directory as the working directory:   cmake -P patch_ixwebsocket.cmake
#
# What and why. IXWebSocket sets `_blockingSend = true;` for every SERVER connection (ixwebsocket/IXWebSocketTransport.cpp, connectToSocket).
# With that setting, sendBinary() called from a thread other than the connection's own read thread (cea-studio-server's per-connection sender
# thread) also flushes the send buffer on the calling thread, which runs a second ix::poll on the same socket. On Windows that poll uses
# WSAEventSelect and waits on the same interrupt event as the read thread; the read thread was then observed to stay blocked, indefinitely,
# in WSAWaitForMultipleEvents with the client's request bytes queued unread on its socket (requests unanswered for 5 s or more). With
# `_blockingSend = false;` sends only queue the data and wake the connection's read thread, which flushes. The exact interleaving inside the
# library was not reconstructed; the effect was shown by a controlled A/B and a watchdog (docs/DEPLOYMENT.md section 9).
# Our sender already throttles on bufferedAmount(), so non-blocking sends do not allow unbounded buffering.
#
# Properties: deterministic (one fixed replacement); idempotent (an already patched tree is accepted, so repeated configurations do not fail);
# strict (a different IXWebSocket version, or a source file that no longer contains the expected line exactly once, stops the configuration with
# an explicit error rather than silently shipping an unpatched or wrongly patched server).

cmake_minimum_required(VERSION 3.25)

set(_expected_version "11.4.6")
set(_version_header "ixwebsocket/IXWebSocketVersion.h")
set(_source "ixwebsocket/IXWebSocketTransport.cpp")

foreach(_f IN ITEMS "${_version_header}" "${_source}")
  if(NOT EXISTS "${_f}")
    message(FATAL_ERROR "patch_ixwebsocket: ${_f} not found in ${CMAKE_CURRENT_SOURCE_DIR}: this is not the IXWebSocket source tree this patch was written for")
  endif()
endforeach()

file(READ "${_version_header}" _header)
if(NOT _header MATCHES "#define IX_WEBSOCKET_VERSION \"${_expected_version}\"")
  message(FATAL_ERROR "patch_ixwebsocket: expected IXWebSocket ${_expected_version} (as pinned in CeaStudioDeps.cmake) but ${_version_header} says otherwise. "
                      "Re-validate the non-blocking-send patch against the new version before updating the pin.")
endif()

file(READ "${_source}" _content)
set(_old "_blockingSend = true;")
set(_new "_blockingSend = false;  // CEA-Kinematics-SWE: patched by cmake/patch_ixwebsocket.cmake")

string(FIND "${_content}" "${_new}" _already)
if(NOT _already EQUAL -1)
  message(STATUS "patch_ixwebsocket: ${_source} is already patched")
  return()
endif()

string(FIND "${_content}" "${_old}" _first)
if(_first EQUAL -1)
  message(FATAL_ERROR "patch_ixwebsocket: the line '${_old}' is missing from ${_source}; the source differs from IXWebSocket ${_expected_version}")
endif()
string(REGEX MATCHALL "_blockingSend = true" _all "${_content}")  # without the trailing semicolon: it would split the list
list(LENGTH _all _count)
if(NOT _count EQUAL 1)
  message(FATAL_ERROR "patch_ixwebsocket: expected exactly one '${_old}' in ${_source} but found ${_count}")
endif()

string(REPLACE "${_old}" "${_new}" _content "${_content}")
file(WRITE "${_source}" "${_content}")
message(STATUS "patch_ixwebsocket: ${_source}: '${_old}' -> '_blockingSend = false;'")
