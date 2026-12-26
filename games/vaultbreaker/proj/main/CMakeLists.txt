idf_component_register(SRCS "main.c" "knob_controls.c" INCLUDE_DIRS ".")
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
