idf_component_register(SRCS "main.c" REQUIRES umts_lab_sim esp_timer)
# Build independent expected values on the host, exclusively from test inputs.
set(ref "${CMAKE_CURRENT_BINARY_DIR}/reference")
set(expected "${CMAKE_CURRENT_BINARY_DIR}/expected.h")
add_custom_command(OUTPUT "${expected}"
    COMMAND cc -std=gnu11 -O2 "${CMAKE_CURRENT_LIST_DIR}/reference.c" -losmogsm -o "${ref}"
    COMMAND "${ref}" "${expected}"
    DEPENDS reference.c ../../fixture.h VERBATIM)
target_sources(${COMPONENT_LIB} PRIVATE "${expected}")
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
