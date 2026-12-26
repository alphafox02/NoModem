cmake_minimum_required(VERSION 3.22)
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/common")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../components/modem/lte_netif/sdkconfig.lte" "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(umts_prach)

# Only this standalone lab build emits internal TX setup checkpoints.
idf_component_get_property(radio_lib esp_sdr COMPONENT_LIB)
target_compile_definitions(${radio_lib} PRIVATE S31_TX_SETUP_TRACE=1 S31_PRACH_REUSE=1)
