# lte_phy: the LTE PHY of the UE (DL decoders, PUSCH/PUCCH encoders, the worker on the other core):
# ported srsRAN code (its headers in third_party/srsran) and two esp-dsp FFT kernels (third_party/esp-dsp).
set(tp ${CMAKE_CURRENT_LIST_DIR}/../../../third_party)
set(dsp ${tp}/esp-dsp/modules)

# Speed: the image builds at -Os; these hot paths at -O2, the deadline-critical ones at -O3.
set(o2 crc sequence cbsegm tc_interl_lte rm_turbo ra modem_table
       zc_sequence dft_pruned symbol_stream pucch1a)
set(o3 turbodecoder_gen msg3_real_encode dl_rar pie_ref ul_precode)
set(os lte_tables mac_pdu system_info vecstub turbodecoder prach_stage
       phy_worker)
# dl_crnti.c is part of dl_rar.c (#include). cell_regs: the cell's REG tables, made at run time
# (CONFIG_LTE_PHY_ANY_CELL only; a fixed-cell build uses pdcch_regs.h's compile-time tables instead).
if(CONFIG_LTE_PHY_ANY_CELL)
  list(APPEND os cell_regs)
endif()
set(c_srcs)
foreach(f ${o2} ${o3} ${os})
  list(APPEND c_srcs "${f}.c")
endforeach()
# A fixed-cell (!CONFIG_LTE_PHY_ANY_CELL) build bakes the REG tables in from pdcch_regs.h: CONFIG_LTE_CELL_DIR's
# (a lab build's private/lab_cell) on the include path first, else the example cell's here (another PCI's tables
# fail a static assert in dl_rar.c).
set(cell)
if(CONFIG_LTE_CELL_DIR)
  set(cell "${CMAKE_CURRENT_LIST_DIR}/../../../${CONFIG_LTE_CELL_DIR}")
endif()
# The vector kernels: esp-dsp's FFTs for the target (aes3: ESP32-S3, arp4: ESP32-S31) and, on the S3, ours
# (PIE; pie_ref.c and msg3_real_encode.c run their C models elsewhere).
if(CONFIG_IDF_TARGET_ESP32S3)
  set(dsp_srcs "${dsp}/fft/float/dsps_fft4r_fc32_aes3_.S" "${dsp}/fft/fixed/dsps_fft2r_sc16_aes3.S")
  set(pie_srcs "rotate_iq_words.S" "pie_pack.S" "pie_rotate.S")
else()
  set(dsp_srcs "${dsp}/fft/float/dsps_fft4r_fc32_arp4.S" "${dsp}/fft/fixed/dsps_fft2r_sc16_arp4.S")
  set(pie_srcs)
endif()

idf_component_register(SRCS ${c_srcs} ${pie_srcs} ${dsp_srcs}
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS ${cell} "." "${tp}/srsran/include"
                       REQUIRES esp_sdr sdr_os)

# The ported code casts between pointer types.
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
# memcpy/memset inlined (ESP-IDF turns the built-ins off on Xtensa; sdr_builtins.h).
target_compile_options(${COMPONENT_LIB} PRIVATE
  "$<$<COMPILE_LANGUAGE:C>:SHELL:-include ${CMAKE_CURRENT_LIST_DIR}/../sdr_os/include/sdr_builtins.h>")
foreach(f ${o2})
  set_source_files_properties("${f}.c" PROPERTIES COMPILE_OPTIONS "-O2")
endforeach()
foreach(f ${o3})
  set_source_files_properties("${f}.c" PROPERTIES COMPILE_OPTIONS "-O3")
endforeach()
# The srsRAN files' debug macros print uint32_t with %d: uint32_t is long on Xtensa (same width).
set_property(SOURCE cbsegm.c modem_table.c rm_turbo.c sequence.c tc_interl_lte.c
             turbodecoder.c
             zc_sequence.c APPEND PROPERTY COMPILE_OPTIONS "-Wno-format")
# newlib math.h defines M_PI and friends only with this feature-test macro.
set_source_files_properties(${c_srcs} PROPERTIES COMPILE_DEFINITIONS "_GNU_SOURCE")
set_source_files_properties(${dsp_srcs} PROPERTIES
  COMPILE_DEFINITIONS "CONFIG_DSP_OPTIMIZED=1"
  INCLUDE_DIRECTORIES "${dsp}/fft/include;${dsp}/common/include")
