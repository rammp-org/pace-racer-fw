cmake_minimum_required(VERSION 3.20)
project(atos_drive_host_supervisor CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# The supervisor, the FOC math helpers and the soft-trip rule, natively, once
# per motor profile; the rest hold, the RTPS rebuild backstop and the network
# watchdog once (they are the same on every profile).
# Header-only on both sides: no espp, no IDF, esp_timer is a stub clock.
#   cmake -S . -B build && cmake --build build && ctest --test-dir build
set(MAIN "${CMAKE_CURRENT_SOURCE_DIR}/../../main")
set(RAMMP "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../external/rammp-rtps/components")
enable_testing()
foreach(profile ninebot flatbot hub20)
  add_executable(test_supervisor_${profile} test_supervisor.cpp)
  target_include_directories(test_supervisor_${profile} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/stub ${MAIN}
    ${RAMMP}/rammp_rtps_interface/include ${RAMMP}/rammp_rtps_messages/include
    ${RAMMP}/rammp_rtps_actions/include ${RAMMP}/rammp_rtps_services/include)
  if(profile STREQUAL "hub20")
    target_compile_definitions(test_supervisor_${profile} PRIVATE ATOS_MOTOR_HUB20)
  elseif(profile STREQUAL "flatbot")
    target_compile_definitions(test_supervisor_${profile} PRIVATE ATOS_MOTOR_FLATBOT)
  endif()
  add_test(NAME supervisor_${profile} COMMAND test_supervisor_${profile})

  add_executable(test_soft_timeout_${profile} test_soft_timeout.cpp)
  target_include_directories(test_soft_timeout_${profile} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/stub ${MAIN}
    ${RAMMP}/rammp_rtps_interface/include ${RAMMP}/rammp_rtps_messages/include
    ${RAMMP}/rammp_rtps_actions/include ${RAMMP}/rammp_rtps_services/include)
  if(profile STREQUAL "hub20")
    target_compile_definitions(test_soft_timeout_${profile} PRIVATE ATOS_MOTOR_HUB20)
  elseif(profile STREQUAL "flatbot")
    target_compile_definitions(test_soft_timeout_${profile} PRIVATE ATOS_MOTOR_FLATBOT)
  endif()
  add_test(NAME soft_timeout_${profile} COMMAND test_soft_timeout_${profile})

  add_executable(test_stall_clear_${profile} test_stall_clear.cpp)
  target_include_directories(test_stall_clear_${profile} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/stub ${MAIN}
    ${RAMMP}/rammp_rtps_interface/include ${RAMMP}/rammp_rtps_messages/include
    ${RAMMP}/rammp_rtps_actions/include ${RAMMP}/rammp_rtps_services/include)
  if(profile STREQUAL "hub20")
    target_compile_definitions(test_stall_clear_${profile} PRIVATE ATOS_MOTOR_HUB20)
  elseif(profile STREQUAL "flatbot")
    target_compile_definitions(test_stall_clear_${profile} PRIVATE ATOS_MOTOR_FLATBOT)
  endif()
  add_test(NAME stall_clear_${profile} COMMAND test_stall_clear_${profile})

  add_executable(test_trip_gate_${profile} test_trip_gate.cpp)
  target_include_directories(test_trip_gate_${profile} PRIVATE ${MAIN})
  if(profile STREQUAL "hub20")
    target_compile_definitions(test_trip_gate_${profile} PRIVATE ATOS_MOTOR_HUB20)
  elseif(profile STREQUAL "flatbot")
    target_compile_definitions(test_trip_gate_${profile} PRIVATE ATOS_MOTOR_FLATBOT)
  endif()
  add_test(NAME trip_gate_${profile} COMMAND test_trip_gate_${profile})
endforeach()

# The stuck-wheel rules and the plant simulation (D58), on the hub20 constants.
add_executable(test_stuck_wheel test_stuck_wheel.cpp)
target_include_directories(test_stuck_wheel PRIVATE ${MAIN})
target_compile_definitions(test_stuck_wheel PRIVATE ATOS_MOTOR_HUB20)
add_test(NAME stuck_wheel COMMAND test_stuck_wheel)

add_executable(test_rest_hold test_rest_hold.cpp)
target_include_directories(test_rest_hold PRIVATE ${MAIN})
add_test(NAME rest_hold COMMAND test_rest_hold)

add_executable(test_link_watch test_link_watch.cpp)
target_include_directories(test_link_watch PRIVATE ${MAIN}
  ${RAMMP}/rammp_rtps_interface/include ${RAMMP}/rammp_rtps_messages/include
  ${RAMMP}/rammp_rtps_actions/include ${RAMMP}/rammp_rtps_services/include)
add_test(NAME link_watch COMMAND test_link_watch)

add_executable(test_net_watch test_net_watch.cpp)
target_include_directories(test_net_watch PRIVATE ${MAIN})
add_test(NAME net_watch COMMAND test_net_watch)

add_executable(test_self_restart test_self_restart.cpp)
target_include_directories(test_self_restart PRIVATE ${MAIN}
  ${RAMMP}/rammp_rtps_interface/include ${RAMMP}/rammp_rtps_messages/include
  ${RAMMP}/rammp_rtps_actions/include ${RAMMP}/rammp_rtps_services/include)
add_test(NAME self_restart COMMAND test_self_restart)

add_executable(test_health test_health.cpp)
target_include_directories(test_health PRIVATE ${MAIN})
add_test(NAME health COMMAND test_health)

add_executable(test_log_ring test_log_ring.cpp)
target_include_directories(test_log_ring PRIVATE ${MAIN})
add_test(NAME log_ring COMMAND test_log_ring)

add_executable(test_boot_record test_boot_record.cpp)
target_include_directories(test_boot_record PRIVATE ${MAIN})
find_package(Threads REQUIRED)
target_link_libraries(test_boot_record PRIVATE Threads::Threads)
add_test(NAME boot_record COMMAND test_boot_record)
