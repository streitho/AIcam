idf_component_register(
    SRCS
        "main.c"
        "maix_hw.c"
        "maix_boot.c"
        "maix_usb.c"
        "maix_wifi.c"
        "maix_ble.c"
        "maix_comm.c"
        "maix_camera.c"
        "maix_cv.c"
        "maix_filters.c"
        "maix_vec3d.c"
        "maix_radar.c"
        "maix_sonic.c"
        "maix_ai.cpp"
        "maix_tflm.cpp"
        "maix_py.c"
        "maix_ui.c"
        "maix_web.c"
        "pocketpy.c"
    INCLUDE_DIRS "."
    EMBED_FILES "boot_movie.mjpeg"
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-format-truncation -Wno-stringop-truncation)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=hcd_port_command")

set_source_files_properties(
    "pocketpy.c"
    PROPERTIES COMPILE_OPTIONS "-Wno-error;-Wno-char-subscripts;-Wno-parentheses;-Wno-unused-function;-Wno-unused-variable;-Wno-maybe-uninitialized;-Wno-format;-Wno-implicit-fallthrough"
)
