# Scoped to the Arm board. ESP-SR and ESP-DL export twelve PIE kernels
# under identical names but with incompatible bias formats. Rename both
# the ESP-DL assembly definitions and C++ calls, never ESP-SR's archive.
idf_component_get_property(arm_dl espressif__esp-dl COMPONENT_LIB)
idf_component_get_property(arm_detector espressif__human_face_detect COMPONENT_LIB)
foreach(shape IN ITEMS 11cn 33cn hwcn)
    foreach(symbol IN ITEMS dl_tie728_s8_conv2d_${shape}
                            dl_tie728_s8_conv2d_${shape}_relu
                            dl_tie728_s8_conv2d_${shape}_prelu
                            dl_tie728_s8_unaligned_conv2d_${shape})
        target_compile_definitions(${arm_dl} PRIVATE "${symbol}=arm_face_${symbol}")
    endforeach()
endforeach()
foreach(lib IN ITEMS ${arm_dl} ${arm_detector})
    target_compile_options(${lib} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:SHELL:-Os>"
        "$<$<COMPILE_LANGUAGE:CXX>:-include${CMAKE_CURRENT_LIST_DIR}/dl_allocator.h>")
endforeach()
target_link_options(${arm_dl} INTERFACE "-Wl,--wrap=_Znwj,--wrap=_Znaj")

# The official Arm port ships this display fix as a manual overlay.
# Compile the shipped file instead of editing the managed package.
idf_component_get_property(arm_gfx espressif2022__esp_emote_gfx COMPONENT_LIB)
get_target_property(arm_gfx_sources ${arm_gfx} SOURCES)
list(FILTER arm_gfx_sources EXCLUDE REGEX "(^|/)gfx_anim[.]c$")
list(APPEND arm_gfx_sources "${PROJECT_DIR}/patches/gfx_anim.c")
set_property(TARGET ${arm_gfx} PROPERTY SOURCES "${arm_gfx_sources}")

# On Windows the component manager resolves a subst drive to its physical
# directory. Extend IDF's __FILE__ redaction to these third-party sources.
idf_component_get_property(arm_dl_dir espressif__esp-dl COMPONENT_DIR)
get_filename_component(arm_managed "${arm_dl_dir}" DIRECTORY)
idf_build_get_property(arm_deps BUILD_COMPONENTS)
foreach(dep IN LISTS arm_deps)
    idf_component_get_property(dir "${dep}" COMPONENT_DIR)
    get_filename_component(parent "${dir}" DIRECTORY)
    if(parent STREQUAL arm_managed)
        idf_component_get_property(lib "${dep}" COMPONENT_LIB)
        get_target_property(kind ${lib} TYPE)
        if(kind STREQUAL "STATIC_LIBRARY")
            target_compile_options(${lib} PRIVATE "-fmacro-prefix-map=${arm_managed}=managed_components")
        endif()
    endif()
endforeach()
