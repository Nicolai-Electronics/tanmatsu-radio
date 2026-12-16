# Tanmatsu radio firmware (ESP32-C6 co-processor for the ESP32-P4).
# The esp-hosted co-processor itself comes from components/esp_hosted
# (git submodule of espressif/esp-hosted-mcu).

set(tanmatsu_dir "tanmatsu")

idf_component_register(
    SRCS
        "${tanmatsu_dir}/tanmatsu_main.c"
        "${tanmatsu_dir}/lora/lora_protocol_server.c"
        "${tanmatsu_dir}/badgelink/badgelink_protocol_server.c"
        "${tanmatsu_dir}/echo/echo_protocol_server.c"
        "${tanmatsu_dir}/infrared/ir_nec_encoder.c"
        "${tanmatsu_dir}/infrared/ir_protocol_server.c"
        "${tanmatsu_dir}/system/system_protocol_server.c"
        "${tanmatsu_dir}/ieee802154/ieee802154_protocol_server.c"
        "${tanmatsu_dir}/cli/tanmatsu_cli.c"
        "${tanmatsu_dir}/ulp_functions.c"
    INCLUDE_DIRS
        "${tanmatsu_dir}"
        "${tanmatsu_dir}/lora"
        "${tanmatsu_dir}/badgelink"
        "${tanmatsu_dir}/echo"
        "${tanmatsu_dir}/infrared"
        "${tanmatsu_dir}/system"
        "${tanmatsu_dir}/ieee802154"
        "${tanmatsu_dir}/cli"
        "${tanmatsu_dir}/ulp"
    REQUIRES
        esp_hosted
        esp_event
        esp_wifi
        esp_timer
        esp_app_format
        nvs_flash
        app_update
        console
        lwip
        heap
        esp_driver_gpio
        esp_driver_spi
        esp_driver_rmt
        esp_driver_ledc
        ulp
)

# The P4 launcher links an esp-hosted 2.x host (esp-hosted-tanmatsu 2.12.3~1).
# These settings keep the radio on the 2.x wire format. See REPORT.md section 4.
if(NOT CONFIG_EH_TRANSPORT_CP_SDIO_MODE_STREAM OR NOT CONFIG_ESP_HOSTED_CP_RPC_V2 OR NOT CONFIG_ESP_HOSTED_CP_FOR_MCU)
    message(FATAL_ERROR "Radio must stay 2.x-wire compatible: SDIO STREAM + RPC V2 + CP_FOR_MCU (see REPORT.md section 4)")
endif()
if(NOT CONFIG_ESP_CACHE_MALLOC)
    message(FATAL_ERROR "SDIO STREAM mode needs CONFIG_ESP_CACHE_MALLOC=y (see REPORT.md section 4.4)")
endif()

if(DEVICE STREQUAL "tanmatsu")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE DEVICE_IS_TANMATSU)
elseif(DEVICE STREQUAL "why2025")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE DEVICE_IS_WHY2025)
endif()

# Tanmatsu ULP (LP core) program
set(ulp_lp_core_sources "${tanmatsu_dir}/ulp/main.c")
set(ulp_exp_dep_srcs "${tanmatsu_dir}/ulp_functions.c")
ulp_embed_binary(tanmatsu_ulp "${ulp_lp_core_sources}" "${ulp_exp_dep_srcs}")
