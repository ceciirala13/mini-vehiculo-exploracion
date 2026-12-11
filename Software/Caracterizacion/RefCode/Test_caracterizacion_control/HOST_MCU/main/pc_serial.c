#include "pc_serial.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "host_config.h"

static SemaphoreHandle_t tx_lock;
static pc_line_cb_t line_cb;
static pc_idle_cb_t idle_cb;

static void pc_task(void *arg) {
  char line[PC_LINE_MAX];
  size_t n = 0;
  bool overflow = false;
  uint8_t buf[64];

  while (1) {
    const int got = usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(100));
    if (idle_cb != NULL) {
      idle_cb();
    }
    for (int i = 0; i < got; i++) {
      const char c = (char)buf[i];
      if (c == '\r' || c == '\n') {
        if (overflow) {
          pc_printf("ERR linea_muy_larga");
        } else if (n > 0) {
          line[n] = '\0';
          line_cb(line);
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

esp_err_t pc_serial_start(pc_line_cb_t cb, pc_idle_cb_t idle) {
  line_cb = cb;
  idle_cb = idle;
  tx_lock = xSemaphoreCreateMutex();
  if (tx_lock == NULL) {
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
  if (xTaskCreate(pc_task, "pc", PC_TASK_STACK, NULL, PC_TASK_PRIORITY, NULL) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

void pc_printf(const char *fmt, ...) {
  char out[1024];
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

  xSemaphoreTake(tx_lock, portMAX_DELAY);
  usb_serial_jtag_write_bytes(out, len, pdMS_TO_TICKS(PC_WRITE_TIMEOUT_MS));
  xSemaphoreGive(tx_lock);
}
