// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

#include "lora_protocol_server.h"
#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "esp_err.h"
#include "eh_cp_feat_peer_data.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lora.h"
#include "nvs.h"
#include "priv_events.h"

#include "hardware.h"

#define LORA_PACKET_QUEUE_SIZE 32

static const char* TAG = "lora";

static lora_handle_t lora_handle = {0};
// Set by app_main once the radio is initialized, read by the RPC RX task: until then (or forever, if the SPI bus
// or radio failed) LoRa commands are NACKed instead of touching lora_handle.
static volatile bool lora_initialized = false;

extern uint8_t protocol_server_reply_buffer[512];

static uint8_t get_board_revision(void) {
    uint8_t      revision = 0;
    nvs_handle_t nvs_handle;
    esp_err_t    res = nvs_open("system", NVS_READONLY, &nvs_handle);
    if (res == ESP_OK) {
        nvs_get_u8(nvs_handle, "board.rev", &revision);
        nvs_close(nvs_handle);
    }
    return revision;
}

static void generate_custom_event(uint32_t event_id, uint8_t* event_data, size_t event_data_len) {
    esp_err_t res = eh_cp_feat_peer_data_send(event_id, event_data, event_data_len);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send event: %s", esp_err_to_name(res));
    }
}

static void lora_protocol_send_nack(uint32_t sequence_number) {
    lora_protocol_header_t* nack_packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
    nack_packet->sequence_number        = sequence_number;
    nack_packet->type                   = LORA_PROTOCOL_TYPE_NACK;
    size_t nack_length                  = sizeof(lora_protocol_header_t);
    generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, nack_length);
}

static void lora_protocol_send_ack(uint32_t sequence_number) {
    lora_protocol_header_t* ack_packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
    ack_packet->sequence_number        = sequence_number;
    ack_packet->type                   = LORA_PROTOCOL_TYPE_ACK;
    size_t ack_length                  = sizeof(lora_protocol_header_t);
    generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, ack_length);
}

static void lora_protocol_get_mode(uint32_t sequence_number) {
    lora_protocol_header_t* mode_packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
    mode_packet->sequence_number        = sequence_number;
    mode_packet->type                   = LORA_PROTOCOL_TYPE_GET_MODE;
    lora_protocol_mode_params_t* mode_params =
        (lora_protocol_mode_params_t*)(protocol_server_reply_buffer + sizeof(lora_protocol_header_t));
    lora_protocol_mode_t mode = LORA_PROTOCOL_MODE_UNKNOWN;
    esp_err_t            res  = lora_get_mode(&lora_handle, &mode);
    if (res == ESP_OK) {
        mode_params->mode    = mode;
        size_t status_length = sizeof(lora_protocol_header_t) + sizeof(lora_protocol_mode_params_t);
        generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, status_length);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_set_mode(uint32_t sequence_number, const uint8_t* payload, size_t payload_length) {
    if (payload_length < sizeof(lora_protocol_mode_params_t)) {
        ESP_LOGW(TAG, "Set mode command received with insufficient data length: %zu bytes", payload_length);
        lora_protocol_send_nack(sequence_number);
        return;
    }
    lora_protocol_mode_params_t* mode_params = (lora_protocol_mode_params_t*)payload;
    esp_err_t                    res         = lora_set_mode(&lora_handle, mode_params->mode);
    if (res == ESP_OK) {
        lora_protocol_send_ack(sequence_number);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_get_config(uint32_t sequence_number) {
    lora_protocol_header_t* config_packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
    config_packet->sequence_number        = sequence_number;
    config_packet->type                   = LORA_PROTOCOL_TYPE_GET_CONFIG;
    lora_protocol_config_params_t* config_params =
        (lora_protocol_config_params_t*)(protocol_server_reply_buffer + sizeof(lora_protocol_header_t));
    esp_err_t res = lora_get_config(&lora_handle, config_params);
    if (res == ESP_OK) {
        size_t status_length = sizeof(lora_protocol_header_t) + sizeof(lora_protocol_config_params_t);
        generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, status_length);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_set_config(uint32_t sequence_number, const uint8_t* config_data, size_t config_length) {
    if (config_length < LORA_PROTOCOL_CONFIG_PARAMS_LEGACY_SIZE) {
        ESP_LOGW(TAG, "Set config command received with insufficient data length: %zu bytes", config_length);
        lora_protocol_send_nack(sequence_number);
        return;
    }

    lora_protocol_config_params_t config_params = {0};
    size_t copy_length = config_length < sizeof(config_params) ? config_length : sizeof(config_params);
    memcpy(&config_params, config_data, copy_length);

    if (config_length <= offsetof(lora_protocol_config_params_t, use_dcdc)) {
        // Configuration command from legacy software (without the use_dcdc flag). Only the presence of
        // use_dcdc itself matters: a client that sends it but not later fields keeps its own choice.
        config_params.use_dcdc = true;  // Enable DC-DC converter
    }

    if (config_params.use_dcdc && (get_board_revision() == 1)) {
        ESP_LOGW(TAG, "Disabled DC-DC converter, not supported on revision 1 board");
        config_params.use_dcdc = false;
    }

    esp_err_t res = lora_set_config(&lora_handle, &config_params);
    if (res == ESP_OK) {
        lora_protocol_send_ack(sequence_number);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_get_status(uint32_t sequence_number) {
    lora_protocol_header_t* status_packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
    status_packet->sequence_number        = sequence_number;
    status_packet->type                   = LORA_PROTOCOL_TYPE_GET_STATUS;
    lora_protocol_status_params_t* status_params =
        (lora_protocol_status_params_t*)(protocol_server_reply_buffer + sizeof(lora_protocol_header_t));
    esp_err_t res = lora_get_status(&lora_handle, status_params);
    if (res == ESP_OK) {
        size_t status_length = sizeof(lora_protocol_header_t) + sizeof(lora_protocol_status_params_t);
        generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, status_length);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_packet_tx(uint32_t sequence_number, const uint8_t* packet_data, size_t packet_length) {
    lora_protocol_lora_packet_t packet = {0};
    // The length field is a uint8_t (and the SX126x payload limit is 255 bytes): a longer packet would wrap
    const size_t max_packet_length = (1U << (8 * sizeof(packet.length))) - 1;
    if (packet_length > max_packet_length) {
        ESP_LOGW(TAG, "Packet TX command received with too much data: %zu bytes (max %zu)", packet_length,
                 max_packet_length);
        lora_protocol_send_nack(sequence_number);
        return;
    }
    memcpy(packet.data, packet_data, packet_length);
    packet.length = packet_length;
    esp_err_t res = lora_send_packet(&lora_handle, &packet);
    if (res == ESP_OK) {
        lora_protocol_send_ack(sequence_number);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_get_rssi_inst(uint32_t sequence_number) {
    float     signal_power = 0;
    esp_err_t res          = lora_get_rssi_inst(&lora_handle, &signal_power);
    if (res == ESP_OK) {
        int raw_int = (int)(-2.0f * signal_power + 0.5f);
        if (raw_int < 0) raw_int = 0;
        if (raw_int > 255) raw_int = 255;
        lora_protocol_header_t* rssi_inst_packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
        rssi_inst_packet->sequence_number        = sequence_number;
        rssi_inst_packet->type                   = LORA_PROTOCOL_TYPE_GET_RSSI_INST;
        lora_protocol_rssi_inst_params_t* params =
            (lora_protocol_rssi_inst_params_t*)(protocol_server_reply_buffer + sizeof(lora_protocol_header_t));
        params->rssi_raw    = (uint8_t)raw_int;
        size_t reply_length = sizeof(lora_protocol_header_t) + sizeof(lora_protocol_rssi_inst_params_t);
        generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, reply_length);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_get_frequency_offset(uint32_t sequence_number) {
    float     frequency_error             = 0;
    float     local_oscillator_offset     = 0;
    float     applied_frequency_offset_hz = 0;
    esp_err_t res = lora_get_frequency_offset(&lora_handle, &frequency_error, &local_oscillator_offset,
                                              &applied_frequency_offset_hz);
    if (res == ESP_OK) {
        lora_protocol_header_t* packet = (lora_protocol_header_t*)protocol_server_reply_buffer;
        packet->sequence_number        = sequence_number;
        packet->type                   = LORA_PROTOCOL_TYPE_GET_FREQUENCY_OFFSET;
        lora_protocol_get_frequency_offset_params_t* params =
            (lora_protocol_get_frequency_offset_params_t*)(protocol_server_reply_buffer +
                                                           sizeof(lora_protocol_header_t));
        params->last_frequency_error_hz     = frequency_error;
        params->local_oscillator_offset_hz  = local_oscillator_offset;
        params->applied_frequency_offset_hz = applied_frequency_offset_hz;
        size_t reply_length = sizeof(lora_protocol_header_t) + sizeof(lora_protocol_get_frequency_offset_params_t);
        generate_custom_event(TANMATSU_EVENT_LORA, protocol_server_reply_buffer, reply_length);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_set_frequency_offset(uint32_t sequence_number, const uint8_t* parameter_data,
                                               size_t parameter_length) {
    if (parameter_length < sizeof(lora_protocol_set_frequency_offset_params_t)) {
        ESP_LOGW(TAG, "Set frequency offset command received with insufficient data length: %zu bytes",
                 parameter_length);
        lora_protocol_send_nack(sequence_number);
        return;
    }
    lora_protocol_set_frequency_offset_params_t* parameters =
        (lora_protocol_set_frequency_offset_params_t*)parameter_data;
    esp_err_t res = lora_set_frequency_offset(&lora_handle, parameters->frequency_offset_hz);
    if (res == ESP_OK) {
        lora_protocol_send_ack(sequence_number);
    } else {
        lora_protocol_send_nack(sequence_number);
    }
}

static void lora_protocol_packet_callback(uint32_t msg_id, const uint8_t* request_buffer, size_t request_length, void* ctx) {
    if (msg_id != TANMATSU_EVENT_LORA) {
        ESP_LOGW(TAG, "Received message with unexpected ID: %d", msg_id);
        return;
    }

    if (request_length < sizeof(lora_protocol_header_t)) {
        ESP_LOGW(TAG, "Received LoRa protocol packet is too short: %zu bytes", request_length);
        lora_protocol_send_nack(0);
        return;
    }

    lora_protocol_header_t* packet = (lora_protocol_header_t*)request_buffer;

    const uint8_t* payload        = request_buffer + sizeof(lora_protocol_header_t);
    size_t         payload_length = request_length - sizeof(lora_protocol_header_t);

    if (!lora_initialized && packet->type != LORA_PROTOCOL_TYPE_ACK && packet->type != LORA_PROTOCOL_TYPE_NACK) {
        ESP_LOGW(TAG, "LoRa radio not available, rejecting command %" PRIu32, packet->type);
        lora_protocol_send_nack(packet->sequence_number);
        return;
    }

    switch (packet->type) {
        case LORA_PROTOCOL_TYPE_ACK:
            // No-op, return ack
            lora_protocol_send_ack(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_NACK:
            // No-op, return nack
            lora_protocol_send_nack(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_GET_MODE:
            lora_protocol_get_mode(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_SET_MODE:
            lora_protocol_set_mode(packet->sequence_number, payload, payload_length);
            break;
        case LORA_PROTOCOL_TYPE_GET_CONFIG:
            lora_protocol_get_config(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_SET_CONFIG:
            lora_protocol_set_config(packet->sequence_number, payload, payload_length);
            break;
        case LORA_PROTOCOL_TYPE_GET_STATUS:
            lora_protocol_get_status(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_PACKET_RX:
            // We don't expect to receive this from the host, return nack
            lora_protocol_send_nack(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_PACKET_TX:
            lora_protocol_packet_tx(packet->sequence_number, payload, payload_length);
            break;
        case LORA_PROTOCOL_TYPE_GET_RSSI_INST:
            lora_protocol_get_rssi_inst(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_GET_FREQUENCY_OFFSET:
            lora_protocol_get_frequency_offset(packet->sequence_number);
            break;
        case LORA_PROTOCOL_TYPE_SET_FREQUENCY_OFFSET:
            lora_protocol_set_frequency_offset(packet->sequence_number, payload, payload_length);
            break;
        default:
            // Unknown type, return nack
            lora_protocol_send_nack(packet->sequence_number);
            break;
    }
}

static void lora_packet_receive_task(void* pvParameters) {
    while (1) {
        uint8_t                 data[sizeof(lora_protocol_header_t) + sizeof(lora_protocol_lora_packet_t) + 255] = {0};
        lora_protocol_header_t* header = (lora_protocol_header_t*)data;
        header->sequence_number        = 0;  // Sequence number is not used
        header->type                   = LORA_PROTOCOL_TYPE_PACKET_RX;
        lora_protocol_lora_packet_t* lora_packet =
            (lora_protocol_lora_packet_t*)(data + sizeof(lora_protocol_header_t));
        if (lora_receive_packet(&lora_handle, lora_packet, portMAX_DELAY) == ESP_OK) {
            size_t total_length =
                sizeof(lora_protocol_header_t) + sizeof(lora_packet_stats_t) + sizeof(uint8_t) + lora_packet->length;
            generate_custom_event(TANMATSU_EVENT_LORA, data, total_length);
        }
    }
    vTaskDelete(NULL);
}

// The protocol callback is registered first, before the (slow) radio reset and even if the SPI bus or radio is
// unavailable, so the host always gets a reply: a NACK while the radio is not usable instead of a timeout.
esp_err_t lora_protocol_initialize(bool spi_bus_ready) {
    esp_err_t res = eh_cp_feat_peer_data_register_callback(TANMATSU_EVENT_LORA, lora_protocol_packet_callback, NULL);
    if (res != ESP_OK) {
        return res;
    }

    if (!spi_bus_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    gpio_hold_dis(BSP_LORA_RESET);  // Give control over the reset GPIO back to the LoRa driver (for now the LoRa radio
                                    // is reset in the init function so we don't care what happens to the pin here)

    res = lora_init_local(&lora_handle, LORA_PACKET_QUEUE_SIZE, BSP_LORA_BUS, BSP_LORA_CS, BSP_LORA_RESET,
                          BSP_LORA_DIO1, BSP_LORA_BUSY);
    if (res != ESP_OK) {
        return res;
    }

    xTaskCreatePinnedToCore(lora_packet_receive_task, "lora_packet_receive_task", 4096, NULL, 10, NULL,
                            CONFIG_SOC_CPU_CORES_NUM - 1);

    lora_initialized = true;
    return ESP_OK;
}

// Re-applies the board-revision rules to a radio that is already configured, after the board revision changed
// through the system protocol: revision 1 boards do not support the DC-DC converter.
esp_err_t lora_protocol_reconfigure(void) {
    if (!lora_initialized || get_board_revision() != 1) {
        return ESP_OK;
    }

    lora_protocol_config_params_t config_params;
    esp_err_t                     res = lora_get_config(&lora_handle, &config_params);
    if (res != ESP_OK || !config_params.use_dcdc) {
        return res;
    }

    ESP_LOGW(TAG, "Disabled DC-DC converter, not supported on revision 1 board");
    config_params.use_dcdc = false;
    return lora_set_config(&lora_handle, &config_params);
}

void lora_prepare_for_deep_sleep(void) {
    gpio_hold_en(BSP_LORA_RESET);
}
