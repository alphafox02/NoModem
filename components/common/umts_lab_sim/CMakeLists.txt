# Build independently of the LTE stack and its provisioning code.
set(uicc "${CMAKE_CURRENT_LIST_DIR}/../../../third_party/onomondo-uicc")
idf_component_register(SRCS "lab_sim.c" "uia1.c" "security.c"
    "../../../third_party/libosmocore/comp128.c"
    "../../modem/lte_ue/s3_aes.c"
    "${uicc}/src/softsim/milenage/milenage.c"
    "${uicc}/src/softsim/crypto/aes-internal.c"
    "${uicc}/src/softsim/crypto/aes-internal-enc.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "${uicc}/include" "${uicc}/src/softsim" "../lte_sec/include")
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
# Keep the internal library symbols separate from Wi-Fi and LTE.
foreach(fn aes_encrypt_init aes_encrypt aes_encrypt_deinit aes_128_encrypt_block
           rijndaelKeySetupEnc rijndaelEncrypt s3_aes128_key s3_aes128_block s3_aes128_wipe
           milenage_f1 milenage_f2345 milenage_generate milenage_auts milenage_opc_gen
           gsm_milenage ss_memzero comp128v1 comp128)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE "${fn}=umts_lab_${fn}")
endforeach()
