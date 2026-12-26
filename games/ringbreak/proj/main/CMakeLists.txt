idf_component_register(SRCS "main.c" "knob_controls.c" INCLUDE_DIRS ".")
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -fno-math-errno)
# shared knob_controls copy is byte-identical to VM master; its compact
# one-line style trips -Werror=misleading-indentation in this project
set_source_files_properties(knob_controls.c PROPERTIES COMPILE_OPTIONS "-Wno-error=misleading-indentation")
