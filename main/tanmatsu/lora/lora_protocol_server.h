#pragma once

#include <stdbool.h>
#include "esp_err.h"

// Always registers the LoRa protocol callback; the radio itself is only initialized when spi_bus_ready is true
esp_err_t lora_protocol_initialize(bool spi_bus_ready);
esp_err_t lora_protocol_reconfigure(void);
// Holds the LoRa reset line so the radio keeps its state while the ESP32-C6 is in deep sleep
void      lora_prepare_for_deep_sleep(void);
