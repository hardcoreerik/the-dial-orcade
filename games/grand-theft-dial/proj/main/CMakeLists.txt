# NOTE: delivered sources live at ../main.c and ../knob_controls.{c,h}.
# For an ESP-IDF build, copy main.c + knob_controls.c/.h into this main/
# directory (standard component layout), then idf.py build.
idf_component_register(SRCS "main.c" "knob_controls.c" INCLUDE_DIRS ".")
target_compile_options(${COMPONENT_LIB} PRIVATE -O3 -fno-math-errno)
set_source_files_properties(knob_controls.c PROPERTIES COMPILE_OPTIONS "-Wno-error=misleading-indentation")
