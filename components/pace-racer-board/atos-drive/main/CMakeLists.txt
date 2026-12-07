idf_component_register(SRC_DIRS "."
                       INCLUDE_DIRS "."
                       LDFRAGMENTS "linker.lf")

# Self-restart guards (D57, last_line.cpp): the panic handler turns the gate
# driver off before the core dump, and every esp_restart() caller leaves a note
# with its return address. INTERFACE, so the wraps apply to the final link (the
# pattern IDF's own bt component uses for esp_panic_handler).
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler"
                                                 "-Wl,--wrap=esp_restart")

# Motor selection (see motor_params.hpp). Default: the NineBot on the dyno.
#   idf.py -DATOS_MOTOR=hub20 build
if(ATOS_MOTOR STREQUAL "hub20")
  target_compile_definitions(${COMPONENT_LIB} PRIVATE ATOS_MOTOR_HUB20)
elseif(ATOS_MOTOR STREQUAL "flatbot")
  target_compile_definitions(${COMPONENT_LIB} PRIVATE ATOS_MOTOR_FLATBOT)
endif()
