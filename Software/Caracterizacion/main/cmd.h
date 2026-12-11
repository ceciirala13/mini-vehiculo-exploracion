/**
 * @file cmd.h
 * @brief Ordenes de texto de la PC (ver README, seccion "Protocolo"), estado periodico (ST),
 *        eventos (EV) y watchdog de la PC.
 */

#pragma once

#include "esp_err.h"

esp_err_t cmd_start(void);
