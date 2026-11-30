idf_component_register(SRCS "boot_hold.c" REQUIRES hal esp_rom)
# The hooks are weak in the bootloader: this pulls the file into the link.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-u bootloader_hooks_include")
