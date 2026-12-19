# esp_sdr: the radio driver. ESP32-S3: a port of ESPARGOS esp-sdr (src/). ESP32-S31: receive through the modem
# diagnostic bus into PARLIO (src/esp32s31/, after s31-sdr); transmit not available yet.
if(IDF_TARGET STREQUAL "esp32s3")
  idf_component_register(SRCS "src/esp_sdr.c" "src/esp_sdr_rx.c" "src/esp_sdr_rx_span.c" "src/esp_sdr_tx.c"
                         INCLUDE_DIRS "include"
                         PRIV_INCLUDE_DIRS "src" "../../../third_party/esp-sdr"
                         REQUIRES sdr_os
                         PRIV_REQUIRES esp_phy esp_hw_support esp_timer heap soc)

  # Keep the static image below the dump banks (as upstream esp-sdr's sram_guard.ld).
  target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/radio_guard.ld")
elseif(IDF_TARGET STREQUAL "esp32s31")
  idf_component_register(SRCS "src/esp32s31/esp_sdr_s31.c" "src/esp32s31/esp_sdr_s31_rx.c"
                              "src/esp32s31/esp_sdr_s31_tx.c"
                         INCLUDE_DIRS "include"
                         PRIV_INCLUDE_DIRS "src/esp32s31"
                         REQUIRES sdr_os
                         PRIV_REQUIRES esp_phy esp_wifi esp_event esp_hw_support esp_system esp_timer heap soc
                                       esp_driver_parlio esp_driver_gpio esp_rom)
  # esp_sdr_s31.c reserves the receive banks with SOC_RESERVE_MEMORY_REGION, which nothing references: keep it.
  target_link_libraries(${COMPONENT_LIB} INTERFACE "-u esp_sdr_init")
else()
  message(FATAL_ERROR "esp_sdr: no radio back-end for ${IDF_TARGET} (ESP32-S3 and ESP32-S31 are supported)")
endif()
