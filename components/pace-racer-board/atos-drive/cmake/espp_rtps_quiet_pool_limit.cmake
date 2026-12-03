# Builds espp/rtps with a MemoryPool.hpp that does not print when a pool is full.
#
# espp/rtps prints "[MemoryPool] RESSOURCE LIMIT EXCEEDED (capacity N, element M bytes)"
# with printf, 71 characters, each time something does not fit a pool. On a wheel the pools
# are 6 on purpose (README, "RTPS peers"), so every participant or endpoint beyond them is
# refused, and under a discovery flood that is one line per refused datagram: the output
# that filled the ethernet console's queue and took the heap on 2026-12-02
# (wheel-coredumps.md, section 13). The refusal itself is unchanged: add() still returns
# false. What is in the pools is in PACE?net (rtps.participants, rtps.proxies).
#
# The header is copied at configure time with the printf taken out, and its directory is
# put ahead of the component's own include directory for the component and everything that
# uses it, so managed_components stays untouched and every translation unit sees the same
# MemoryPool. The build stops if a new espp/rtps changes this code.
idf_component_get_property(rtps_lib espp__rtps COMPONENT_LIB)
idf_component_get_property(rtps_dir espp__rtps COMPONENT_DIR)
set(pool_src "${rtps_dir}/include/rtps/storages/MemoryPool.hpp")
set(pool_inc "${CMAKE_BINARY_DIR}/espp_rtps_include")
set(pool_out "${pool_inc}/rtps/storages/MemoryPool.hpp")

file(READ "${pool_src}" pool_text)
set(pool_print "      printf(\"[MemoryPool] RESSOURCE LIMIT EXCEEDED (capacity %u, element %u bytes)\\n\",\n             static_cast<unsigned>(SIZE), static_cast<unsigned>(sizeof(TYPE)));\n      return false;\n")
string(FIND "${pool_text}" "${pool_print}" at)
if(at EQUAL -1)
  message(FATAL_ERROR "espp/rtps: MemoryPool::add() has changed; "
                      "review cmake/espp_rtps_quiet_pool_limit.cmake")
endif()
string(REPLACE "${pool_print}" "      return false; // atos-drive: the pool-limit printf is taken out (cmake/espp_rtps_quiet_pool_limit.cmake)\n" pool_patched "${pool_text}")
file(CONFIGURE OUTPUT "${pool_out}" CONTENT "${pool_patched}" @ONLY)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${pool_src}")

target_include_directories(${rtps_lib} BEFORE PUBLIC "${pool_inc}")
