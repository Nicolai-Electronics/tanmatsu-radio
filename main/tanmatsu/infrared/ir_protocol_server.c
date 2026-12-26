#include "ir_protocol_server.h"
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "eh_cp_feat_peer_data.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "ir_nec_encoder.h"
#include "nvs.h"
#include "priv_events.h"
#include "hardware.h"

// Maximum number of RMT transactions in flight (queued or transmitting)
#define IR_TX_QUEUE_DEPTH 4

static const char*          TAG         = "ir";
static rmt_channel_handle_t tx_channel  = NULL;
static rmt_encoder_handle_t nec_encoder = NULL;

// rmt_transmit() does not copy its payload: the encoder reads it until the
// transaction finishes, long after the RPC request buffer has been freed. At
// most IR_TX_QUEUE_DEPTH transactions are in flight, so with one extra slot
// the slot being written is never one the driver is still reading.
// Only written from the peer-data dispatch (RPC RX) context.
static ir_nec_scan_code_t tx_payloads[IR_TX_QUEUE_DEPTH + 1];
static size_t             tx_payload_index = 0;

extern uint8_t protocol_server_reply_buffer[512];

static void generate_custom_event(uint32_t event_id, uint8_t* event_data, size_t event_data_len) {
    esp_err_t res = eh_cp_feat_peer_data_send(event_id, event_data, event_data_len);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send event: %s", esp_err_to_name(res));
    }
}

static void infrared_protocol_send_nack(uint32_t sequence_number) {
    infrared_protocol_header_t packet = {
        .sequence_number = sequence_number,
        .type            = INFRARED_PROTOCOL_TYPE_NACK,
    };
    generate_custom_event(TANMATSU_EVENT_IR, (uint8_t*)&packet, sizeof(infrared_protocol_header_t));
}

static void infrared_protocol_send_ack(uint32_t sequence_number) {
    infrared_protocol_header_t packet = {
        .sequence_number = sequence_number,
        .type            = INFRARED_PROTOCOL_TYPE_ACK,
    };
    generate_custom_event(TANMATSU_EVENT_IR, (uint8_t*)&packet, sizeof(infrared_protocol_header_t));
}

// Builds the channel and encoder in local handles and only publishes them to tx_channel and nec_encoder once
// everything succeeded. On failure whatever was created is deleted again, so both stay NULL: the transmitter is
// reported as unavailable and a later infrared_protocol_reconfigure() can retry.
static esp_err_t initialize_infrared_driver(void) {
    rmt_channel_handle_t channel = NULL;
    rmt_encoder_handle_t encoder = NULL;

    rmt_tx_channel_config_t tx_channel_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = 1000000,  // 1MHz, 1 tick = 1us
        .mem_block_symbols = 64,       // amount of RMT symbols that the channel can store at a time
        .trans_queue_depth = IR_TX_QUEUE_DEPTH,  // must match the size of tx_payloads
        .gpio_num          = BSP_IR_TX,
    };

    esp_err_t res = rmt_new_tx_channel(&tx_channel_cfg, &channel);
    if (res != ESP_OK) {
        goto fail;
    }

    rmt_carrier_config_t carrier_cfg = {
        .duty_cycle   = 0.33,
        .frequency_hz = 38000,  // 38KHz
    };
    res = rmt_apply_carrier(channel, &carrier_cfg);
    if (res != ESP_OK) {
        goto fail;
    }

    ir_nec_encoder_config_t nec_encoder_cfg = {
        .resolution = 1000000,  // 1MHz, 1 tick = 1us
    };

    res = rmt_new_ir_nec_encoder(&nec_encoder_cfg, &encoder);
    if (res != ESP_OK) {
        goto fail;
    }

    res = rmt_enable(channel);
    if (res != ESP_OK) {
        goto fail;
    }

    tx_channel  = channel;
    nec_encoder = encoder;
    return ESP_OK;

fail:
    if (encoder != NULL) {
        rmt_del_encoder(encoder);
    }
    if (channel != NULL) {
        rmt_del_channel(channel);  // Never enabled on any failure path, so it can be deleted directly
    }
    return res;
}

static void ir_protocol_get_information(uint32_t sequence_number) {
    infrared_protocol_header_t* packet = (infrared_protocol_header_t*)protocol_server_reply_buffer;
    packet->sequence_number            = sequence_number;
    packet->type                       = INFRARED_PROTOCOL_TYPE_GET_INFORMATION;
    infrared_protocol_information_t* information =
        (infrared_protocol_information_t*)(protocol_server_reply_buffer + sizeof(infrared_protocol_header_t));
    information->available = (tx_channel != NULL && nec_encoder != NULL);
    generate_custom_event(TANMATSU_EVENT_IR, protocol_server_reply_buffer,
                          sizeof(infrared_protocol_header_t) + sizeof(infrared_protocol_information_t));
}

static void ir_protocol_set_configuration(uint32_t sequence_number, const uint8_t* payload, size_t payload_length) {
    if (payload_length != sizeof(infrared_protocol_configuration_t)) {
        ESP_LOGW(TAG, "Failed to apply infrared configuration: unexpected length (%zu)", payload_length);
        infrared_protocol_send_nack(sequence_number);
        return;
    }

    // Work on a copy: the request buffer is read-only
    infrared_protocol_configuration_t config_copy;
    memcpy(&config_copy, payload, sizeof(config_copy));
    infrared_protocol_configuration_t* config = &config_copy;

    if (nec_encoder == NULL || tx_channel == NULL) {
        infrared_protocol_send_nack(sequence_number);
        return;
    }

    float duty_cycle = config->duty_cycle / 256.0f;

    if (config->frequency_hz < 2000) {
        config->frequency_hz = 2000;  // Minimum 2kHz
    }

    if (duty_cycle > 0.5f) {
        duty_cycle = 0.5f;  // Maximum 50%
    }

    rmt_carrier_config_t carrier_cfg = {
        .duty_cycle   = duty_cycle,
        .frequency_hz = config->frequency_hz,
    };
    esp_err_t res = rmt_apply_carrier(tx_channel, &carrier_cfg);

    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to apply infrared configuration: %s", esp_err_to_name(res));
        infrared_protocol_send_nack(sequence_number);
        return;
    }

    infrared_protocol_send_ack(sequence_number);
}

static void ir_protocol_send_nec(uint32_t sequence_number, const uint8_t* data, size_t data_len) {
    if (data_len != sizeof(ir_nec_scan_code_t)) {
        ESP_LOGW(TAG, "Received IR data with unexpected length: %zu", data_len);
        infrared_protocol_send_nack(sequence_number);
        return;
    }

    if (tx_channel == NULL || nec_encoder == NULL) {
        ESP_LOGE(TAG, "Infrared not available");
        infrared_protocol_send_nack(sequence_number);
        return;
    }

    rmt_transmit_config_t transmit_config = {
        .loop_count = 0,  // no loop
    };

    ir_nec_scan_code_t* scan_code = &tx_payloads[tx_payload_index];
    memcpy(scan_code, data, sizeof(ir_nec_scan_code_t));
    esp_err_t res = rmt_transmit(tx_channel, nec_encoder, scan_code, sizeof(ir_nec_scan_code_t), &transmit_config);

    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send infrared NEC code");
        infrared_protocol_send_nack(sequence_number);
        return;
    }

    // Advance only on success: a failed transmit left no transaction using this slot
    tx_payload_index = (tx_payload_index + 1) % (IR_TX_QUEUE_DEPTH + 1);

    infrared_protocol_send_ack(sequence_number);
}

static void ir_protocol_packet_callback(uint32_t msg_id, const uint8_t* request_buffer, size_t request_length, void* ctx) {
    if (msg_id != TANMATSU_EVENT_IR) {
        ESP_LOGW(TAG, "Received message with unexpected ID: %" PRIu32, msg_id);
        return;
    }
    if (request_length < sizeof(infrared_protocol_header_t)) {
        ESP_LOGW(TAG, "Received infrared protocol packet is too short: %zu bytes", request_length);
        infrared_protocol_send_nack(0);
        return;
    }

    infrared_protocol_header_t* packet = (infrared_protocol_header_t*)request_buffer;

    const uint8_t* payload        = request_buffer + sizeof(infrared_protocol_header_t);
    size_t         payload_length = request_length - sizeof(infrared_protocol_header_t);

    switch (packet->type) {
        case INFRARED_PROTOCOL_TYPE_ACK:
            // No-op, return ack
            infrared_protocol_send_ack(packet->sequence_number);
            break;
        case INFRARED_PROTOCOL_TYPE_NACK:
            // No-op, return nack
            infrared_protocol_send_nack(packet->sequence_number);
            break;
        case INFRARED_PROTOCOL_TYPE_GET_INFORMATION:
            ir_protocol_get_information(packet->sequence_number);
            break;
        case INFRARED_PROTOCOL_TYPE_SET_CONFIGURATION: {
            ir_protocol_set_configuration(packet->sequence_number, payload, payload_length);
            break;
        }
        case INFRARED_PROTOCOL_TYPE_SEND_NEC:
            ir_protocol_send_nec(packet->sequence_number, payload, payload_length);
            break;
        default:
            // Unknown type, return nack
            infrared_protocol_send_nack(packet->sequence_number);
            break;
    }
}

esp_err_t infrared_protocol_initialize(void) {
    esp_err_t res;

    res = infrared_protocol_reconfigure();
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reconfigure: %s", esp_err_to_name(res));
        return res;
    }

    res = eh_cp_feat_peer_data_register_callback(TANMATSU_EVENT_IR, ir_protocol_packet_callback, NULL);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register IR protocol callback: %s", esp_err_to_name(res));
        return res;
    }

    return ESP_OK;
}

static void deinitialize_infrared_driver(void) {
    rmt_tx_wait_all_done(tx_channel, 500);  // Let queued frames finish; a timeout just aborts them below
    rmt_disable(tx_channel);
    rmt_del_encoder(nec_encoder);
    rmt_del_channel(tx_channel);
    nec_encoder = NULL;
    tx_channel  = NULL;
}

// Brings the IR transmitter in line with the board revision stored in NVS: started on revision 2 and later,
// stopped on earlier revisions (so a revision change through the system protocol works in both directions).
esp_err_t infrared_protocol_reconfigure(void) {
    uint8_t      revision = 0;
    nvs_handle_t nvs_handle;
    if (nvs_open("system", NVS_READONLY, &nvs_handle) == ESP_OK) {
        nvs_get_u8(nvs_handle, "board.rev", &revision);
        nvs_close(nvs_handle);
    }

    bool running = (tx_channel != NULL && nec_encoder != NULL);

    if (revision >= 2) {
        if (!running) {
            esp_err_t res = initialize_infrared_driver();
            if (res != ESP_OK) {
                ESP_LOGE(TAG, "Failed to initialize IR transmitter: %s", esp_err_to_name(res));
                return res;
            }
            ESP_LOGI(TAG, "Initialized the IR transmitter");
        }
    } else {
        if (running) {
            deinitialize_infrared_driver();
            ESP_LOGI(TAG, "Stopped the IR transmitter");
        }
        ESP_LOGI(TAG, "IR transmitter not available on this board revision (rev. %u)", revision);
    }
    return ESP_OK;
}
