/**
 * @file pc_link.c
 * @brief Enlace con la PC por USB-Serial-JTAG (ver pc_link.h). Basado en HOST_MCU/main/pc_serial.c.
 */

#include "pc_link.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static SemaphoreHandle_t tx_lock;
static SemaphoreHandle_t log_lock;
static pc_line_cb_t s_line_cb;
static pc_idle_cb_t s_idle_cb;

static void pc_task(void *arg) {
  char line[PC_LINE_MAX];
  size_t n = 0;
  bool overflow = false;
  uint8_t buf[64];

  while (1) {
    const int got = usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(100));
    if (s_idle_cb != NULL) {
      s_idle_cb();
    }
    for (int i = 0; i < got; i++) {
      const char c = (char)buf[i];
      if (c == '\r' || c == '\n') {
        if (overflow) {
          pc_printf("ERR linea_muy_larga");
        } else if (n > 0) {
          line[n] = '\0';
          s_line_cb(line);
        }
        n = 0;
        overflow = false;
      } else if (n < sizeof(line) - 1) {
        line[n++] = c;
      } else {
        overflow = true;
      }
    }
  }
}

static void write_line(const char *text, int len) {
  xSemaphoreTake(tx_lock, portMAX_DELAY);
  usb_serial_jtag_write_bytes(text, len, pdMS_TO_TICKS(PC_WRITE_TIMEOUT_MS));
  xSemaphoreGive(tx_lock);
}

void pc_printf(const char *fmt, ...) {
  char out[512];
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(out, sizeof(out) - 2, fmt, ap);
  va_end(ap);
  if (len < 0) {
    return;
  }
  if (len > (int)sizeof(out) - 3) {
    len = sizeof(out) - 3;
  }
  out[len++] = '\r';
  out[len++] = '\n';
  write_line(out, len);
}

// Logs de ESP-IDF: se juntan hasta el fin de linea y salen como "# ..." (la PC los trata como texto)
static char s_pend[200];
static size_t s_plen;

static int log_vprintf(const char *fmt, va_list ap) {
  char tmp[256];
  int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
  if (n < 0) {
    return n;
  }
  if (n >= (int)sizeof(tmp)) {
    n = sizeof(tmp) - 1;
  }
  xSemaphoreTake(log_lock, portMAX_DELAY);
  for (int i = 0; i < n; i++) {
    const char c = tmp[i];
    if (c == '\n') {
      if (s_plen > 0) {
        pc_printf("# %.*s", (int)s_plen, s_pend);
      }
      s_plen = 0;
    } else if (c != '\r' && s_plen < sizeof(s_pend)) {
      s_pend[s_plen++] = c;
    }
  }
  xSemaphoreGive(log_lock);
  return n;
}

esp_err_t pc_link_start(pc_line_cb_t line_cb, pc_idle_cb_t idle_cb) {
  s_line_cb = line_cb;
  s_idle_cb = idle_cb;
  tx_lock = xSemaphoreCreateMutex();
  log_lock = xSemaphoreCreateMutex();
  if (tx_lock == NULL || log_lock == NULL) {
    return ESP_ERR_NO_MEM;
  }
  usb_serial_jtag_driver_config_t cfg = {
    .rx_buffer_size = PC_RX_BUF,
    .tx_buffer_size = PC_TX_BUF,
  };
  esp_err_t err = usb_serial_jtag_driver_install(&cfg);
  if (err != ESP_OK) {
    return err;
  }
  esp_log_set_vprintf(log_vprintf);
  if (xTaskCreatePinnedToCore(pc_task, "pc", PC_TASK_STACK, NULL, PC_TASK_PRIO, NULL, 0) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
