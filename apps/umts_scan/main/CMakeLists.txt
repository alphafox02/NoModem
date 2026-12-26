set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# The console (app_main.c, on apps/lab_shell.c) and the WCDMA cell search, which
# lives in the umts_phy component (plain C, also built on the PC: see its test/).
idf_component_register(SRCS "app_main.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES esp_sdr sdr_os umts_phy esp_timer)
