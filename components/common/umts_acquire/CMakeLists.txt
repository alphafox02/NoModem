idf_component_register(SRCS "acquire.c" INCLUDE_DIRS "include" REQUIRES umts_phy umts_si)
target_compile_options(${COMPONENT_LIB} PRIVATE -O3)
