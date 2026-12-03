cmake_minimum_required(VERSION 3.20)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(EXTRA_COMPONENT_DIRS
  "../../../components/"
  # Shared RTPS topic/type definitions (rammp-org/rammp-rtps, git submodule).
  "../../../external/rammp-rtps/components/"
)

set(
  COMPONENTS
  "main esptool_py pace-racer-board rammp_rtps_interface nvs_flash"
  CACHE STRING
  "List of components to include"
  )

project(pace_racer_atos_drive)

include(cmake/espp_rtps_espp_peers_only.cmake)
include(cmake/espp_rtps_quiet_pool_limit.cmake)

set(CMAKE_CXX_STANDARD 20)
