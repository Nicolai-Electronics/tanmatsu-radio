/*
 * SPDX-FileCopyrightText: 2021-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Tanmatsu copy of the esp-hosted-mcu co-processor CLI, see tanmatsu_cli.c.
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the radio CLI (REPL on the configured console) from a separate task.
 *
 * Call after eh_cp_init(). Returns immediately; the console is probed in the background.
 */
esp_err_t tanmatsu_cli_start(void);

/**
 * @brief Start the radio CLI in the calling task (blocks while probing the console).
 *
 * @param prompt Prompt string, or NULL for the default "radio> ".
 */
esp_err_t tanmatsu_cli_start_now(const char* prompt);

/**
 * @brief Stop the radio CLI.
 */
void tanmatsu_cli_stop(void);

/**
 * @brief (Re-)register the radio CLI commands with esp_console.
 */
int tanmatsu_cli_register_commands(void);

#ifdef __cplusplus
}
#endif
