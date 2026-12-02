# Builds espp/rtps's EsppTransport.cpp with a 1472 B per-datagram receive buffer instead of
# 8192 B (D50).
#
# Each datagram the reactor hands a worker goes through espp::UdpSocket::receive(), which
# allocates a zeroed buffer of ReceiveConfig::buffer_size with new[] for the recvfrom() and then
# copies the datagram out of it. EsppTransport fixes that size at 8 KB when fragmentation is
# off; espp/rtps 1.4.3 (and upstream through 1.4.9) has no Kconfig for it. With two receive
# workers that is up to 16 KB of transient heap in two 8 KB blocks, and on a fragmented heap
# the new[] fails and aborts: on 2026-12-02 a MIB reboot panicked both chair wheels on fw
# 0.4.14 in exactly this allocation (rammp-org/pace-racer-fw#31).
#
# lwIP on the wheel does not reassemble IPv4 fragments (CONFIG_LWIP_IP4_REASSEMBLY off, checked
# below), so the largest datagram a socket can ever deliver is one Ethernet frame's payload:
# 1500 B MTU - 20 B IPv4 header - 8 B UDP header = 1472 B. A buffer of that size truncates
# nothing.
#
# The source is rewritten at configure time, as cmake/espp_rtps_espp_peers_only.cmake does, so
# managed_components stays untouched, and the build stops if a new espp/rtps changes this code.
if(NOT DEFINED CONFIG_LWIP_MAX_SOCKETS)
  message(FATAL_ERROR "sdkconfig values are not visible here; the checks below would pass "
                      "vacuously (cmake/espp_rtps_receive_buffer.cmake)")
endif()
if(CONFIG_LWIP_IP4_REASSEMBLY)
  message(FATAL_ERROR "CONFIG_LWIP_IP4_REASSEMBLY is on: a reassembled datagram can exceed "
                      "1472 B; review cmake/espp_rtps_receive_buffer.cmake")
endif()
if(CONFIG_RTPS_ENABLE_FRAGMENTATION)
  message(FATAL_ERROR "CONFIG_RTPS_ENABLE_FRAGMENTATION is on; "
                      "review cmake/espp_rtps_receive_buffer.cmake")
endif()

idf_component_get_property(rtps_lib espp__rtps COMPONENT_LIB)
idf_component_get_property(rtps_dir espp__rtps COMPONENT_DIR)
set(transport_src "${rtps_dir}/src/communication/EsppTransport.cpp")
set(transport_out "${CMAKE_BINARY_DIR}/espp_rtps/EsppTransport.cpp")

file(READ "${transport_src}" transport_text)
set(rx_size "#else\n  receive_config.buffer_size = 1024 * 8;\n#endif\n")
string(FIND "${transport_text}" "${rx_size}" at)
if(at EQUAL -1)
  message(FATAL_ERROR "espp/rtps: EsppTransport::startReceiver()'s receive buffer size has "
                      "changed; review cmake/espp_rtps_receive_buffer.cmake")
endif()
string(REPLACE "${rx_size}" "#else\n  receive_config.buffer_size = 1472; // atos-drive D50: one Ethernet frame's UDP payload, lwIP does no reassembly\n#endif\n" transport_patched "${transport_text}")
file(CONFIGURE OUTPUT "${transport_out}" CONTENT "${transport_patched}" @ONLY)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${transport_src}")

get_target_property(rtps_sources ${rtps_lib} SOURCES)
list(TRANSFORM rtps_sources REPLACE ".*/src/communication/EsppTransport\\.cpp$" "${transport_out}")
if(NOT "${transport_out}" IN_LIST rtps_sources)
  message(FATAL_ERROR "espp/rtps: EsppTransport.cpp isn't among the component's sources")
endif()
set_target_properties(${rtps_lib} PROPERTIES SOURCES "${rtps_sources}")
