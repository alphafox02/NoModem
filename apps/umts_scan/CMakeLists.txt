# umts_scan: looks for a WCDMA (UTRA FDD) cell and locks its downlink sync.
# Receive only (no_tx.cmake after the link); no SIM, no lab, nothing from private/.
cmake_minimum_required(VERSION 3.22)

# Everything is vendored: no component manager, no network at configure time.
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/common")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../components/modem/lte_netif/sdkconfig.lte"
                       "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only main and what it REQUIRES (plus IDF's common components).
idf_build_set_property(MINIMAL_BUILD ON)
# No home paths in the image or its debug info.
get_filename_component(repo "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
foreach(map "$ENV{HOME}=~" "$ENV{IDF_PATH}=/IDF" "${repo}=.") # the last match wins
  if(NOT map MATCHES "^=")
    idf_build_set_property(COMPILE_OPTIONS "-ffile-prefix-map=${map}" APPEND)
  endif()
endforeach()
project(umts_scan)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf>
          -P ${CMAKE_CURRENT_LIST_DIR}/no_tx.cmake)
