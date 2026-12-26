# umts_phy: WCDMA (UTRA FDD) receive DSP for the ESP32-S31 software UE.
# Portable C kernels (also built on the PC, see test/); no transmit code.
idf_component_register(SRCS "umts_codes.c" "umts_sync.c" "umts_ssc_table.c"
                            "umts_resamp.c" "umts_rrc.c" "umts_frame.c" "umts_fe.c"
                            "umts_bch.c"
                       INCLUDE_DIRS "include")
# The correlators and filters are hot loops; the PC tests build them the same way.
set_source_files_properties(umts_sync.c umts_resamp.c umts_rrc.c umts_frame.c umts_fe.c
                            PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
