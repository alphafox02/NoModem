idf_component_register(SRCS "prach.c" "aich.c" "rach_message.c" "fach.c" "dpdch.c" "dch_rx.c" INCLUDE_DIRS "include")

# Keep integer sample indexing and matched filters off the size-optimized path.
set_source_files_properties(aich.c fach.c dch_rx.c PROPERTIES COMPILE_OPTIONS "-O3")
