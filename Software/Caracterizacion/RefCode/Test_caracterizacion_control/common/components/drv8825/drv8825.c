#include "drv8825.h"

#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

// Tiempo de setup de DIR antes del flanco de STEP: 650 ns min (datasheet), se deja margen
#define DRV8825_DIR_SETUP_US 5

esp_err_t drv8825_init(drv8825_t *m) {
  gpio_config_t io = {
    .pin_bit_mask = (1ULL << m->pin_step) | (1ULL << m->pin_dir),
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
  };
  esp_err_t err = gpio_config(&io);
  if (err != ESP_OK) {
    return err;
  }

  m->timer = NULL;
  m->position = 0;
  m->dir_cur = 0;
  m->dir_req = 0;
  m->step_level = 0;
  m->active = false;
  m->remaining = 0;
  m->half_us = 0;
  m->cur_half_us = 0;
  m->lim_cnt = 0;
  m->lim_hit = 0;
  if (m->lim_confirm < 1) {
    m->lim_confirm = 1;
  }

  err = gpio_set_level(m->pin_step, 0);
  if (err != ESP_OK) {
    return err;
  }
  return gpio_set_level(m->pin_dir, 0);
}

esp_err_t drv8825_set_dir(drv8825_t *m, int dir) {
  m->dir_cur = dir ? 1 : 0;
  m->dir_req = m->dir_cur;
  esp_err_t err = gpio_set_level(m->pin_dir, dir ? 1 : 0);
  if (err != ESP_OK) {
    return err;
  }
  esp_rom_delay_us(DRV8825_DIR_SETUP_US);
  return ESP_OK;
}

esp_err_t drv8825_move(drv8825_t *m, uint32_t steps, uint32_t steps_per_s) {
  if (steps_per_s < DRV8825_STEP_RATE_MIN || steps_per_s > DRV8825_STEP_RATE_MAX) {
    return ESP_ERR_INVALID_ARG;
  }

  // Ciclo de trabajo del 50%: el DRV8825 pide al menos 1.9 us en alto y en bajo
  uint32_t half_period_us = 1000000 / steps_per_s / 2;

  // El paso se da en el flanco de subida de STEP
  for (uint32_t i = 0; i < steps; i++) {
    gpio_set_level(m->pin_step, 1);
    esp_rom_delay_us(half_period_us);
    gpio_set_level(m->pin_step, 0);
    esp_rom_delay_us(half_period_us);
  }
  return ESP_OK;
}

// Semiperiodo de STEP [us] para una velocidad en pasos/s
static uint32_t half_period_us(uint32_t steps_per_s) {
  return 1000000 / steps_per_s / 2;
}

// Se llama cada medio periodo de STEP. El paso se da en el flanco de subida
static bool IRAM_ATTR step_timer_cb(gptimer_handle_t timer, const gptimer_alarm_event_data_t *ev,
                                    void *arg) {
  drv8825_t *m = (drv8825_t *)arg;

  if (m->step_level) {
    m->step_level = 0;
    gpio_ll_set_level(&GPIO, m->pin_step, 0);
    // DIR solo cambia con STEP en bajo: queda medio periodo de setup antes del proximo flanco
    if (m->dir_req != m->dir_cur) {
      m->dir_cur = m->dir_req;
      gpio_ll_set_level(&GPIO, m->pin_dir, m->dir_cur);
    }
    if (m->remaining == 0) {
      gptimer_stop(timer);
      m->active = false;
      return false;
    }
  } else {
    // Finales de carrera: se revisan antes de dar el paso
    if (m->use_limits) {
      int hit = 0;
      const gpio_num_t fwd = m->lim_pin[m->dir_cur];
      const gpio_num_t back = m->lim_pin[!m->dir_cur];
      if (fwd != GPIO_NUM_NC && gpio_ll_get_level(&GPIO, fwd) == m->lim_active_level) {
        hit = m->dir_cur + 1;   // Llego al FC del sentido de giro
      } else if (m->lim_back_armed && back != GPIO_NUM_NC &&
                 gpio_ll_get_level(&GPIO, back) == m->lim_active_level) {
        hit = m->dir_cur + 3;   // Se presiono el FC de atras: el sentido de DIR esta invertido
      }
      if (hit) {
        if (++m->lim_cnt >= m->lim_confirm) {
          gptimer_stop(timer);
          m->remaining = 0;
          m->lim_hit = hit;
          m->active = false;
        }
        return false;   // Sin paso: se vuelve a leer en el proximo semiperiodo
      }
      m->lim_cnt = 0;
    }
    m->step_level = 1;
    gpio_ll_set_level(&GPIO, m->pin_step, 1);
    m->position += m->dir_cur ? 1 : -1;
    if (m->remaining > 0) {
      m->remaining--;
    }
  }

  // Cambio de velocidad en caliente: el nuevo semiperiodo rige desde el proximo ciclo
  if (m->half_us != m->cur_half_us) {
    gptimer_alarm_config_t alarm = {
      .alarm_count = m->half_us,
      .reload_count = 0,
      .flags.auto_reload_on_alarm = true,
    };
    gptimer_set_alarm_action(timer, &alarm);
    m->cur_half_us = m->half_us;
  }
  return false;
}

static esp_err_t start(drv8825_t *m, int32_t steps, uint32_t steps_per_s) {
  if (steps_per_s < DRV8825_STEP_RATE_MIN || steps_per_s > DRV8825_STEP_RATE_MAX) {
    return ESP_ERR_INVALID_ARG;
  }
  if (m->active) {
    return ESP_ERR_INVALID_STATE;
  }

  esp_err_t err;
  if (m->timer == NULL) {
    gptimer_handle_t timer = NULL;
    gptimer_config_t cfg = {
      .clk_src = GPTIMER_CLK_SRC_DEFAULT,
      .direction = GPTIMER_COUNT_UP,
      .resolution_hz = 1000000,
    };
    gptimer_event_callbacks_t cbs = { .on_alarm = step_timer_cb };

    err = gptimer_new_timer(&cfg, &timer);
    if (err != ESP_OK) {
      return err;
    }
    err = gptimer_register_event_callbacks(timer, &cbs, m);
    if (err == ESP_OK) {
      err = gptimer_enable(timer);
    }
    if (err != ESP_OK) {
      gptimer_del_timer(timer);
      return err;
    }
    m->timer = timer;
  }

  gptimer_handle_t timer = (gptimer_handle_t)m->timer;
  m->half_us = half_period_us(steps_per_s);
  m->cur_half_us = m->half_us;
  m->remaining = steps;
  m->step_level = 0;
  m->lim_cnt = 0;
  m->lim_hit = 0;
  // El FC de atras solo vigila si estaba libre al arrancar (se puede salir de un FC presionado)
  m->lim_back_armed = false;
  if (m->use_limits && m->lim_pin[!m->dir_cur] != GPIO_NUM_NC) {
    m->lim_back_armed = gpio_get_level(m->lim_pin[!m->dir_cur]) != m->lim_active_level;
  }

  gptimer_alarm_config_t alarm = {
    .alarm_count = m->half_us,
    .reload_count = 0,
    .flags.auto_reload_on_alarm = true,
  };
  err = gptimer_set_raw_count(timer, 0);
  if (err == ESP_OK) {
    err = gptimer_set_alarm_action(timer, &alarm);
  }
  if (err != ESP_OK) {
    return err;
  }

  m->active = true;
  err = gptimer_start(timer);
  if (err != ESP_OK) {
    m->active = false;
  }
  return err;
}

esp_err_t drv8825_run(drv8825_t *m, uint32_t steps_per_s) {
  return start(m, -1, steps_per_s);
}

esp_err_t drv8825_run_steps(drv8825_t *m, uint32_t steps, uint32_t steps_per_s) {
  if (steps == 0) {
    return ESP_OK;
  }
  return start(m, (int32_t)steps, steps_per_s);
}

esp_err_t drv8825_stop(drv8825_t *m) {
  if (m->timer != NULL) {
    // Devuelve ESP_ERR_INVALID_STATE si la ISR ya lo detuvo al terminar los pasos
    gptimer_stop((gptimer_handle_t)m->timer);
  }
  m->active = false;
  m->remaining = 0;

  // Si se detuvo con STEP en alto el pulso queda corto, pero ya conto el paso
  m->step_level = 0;
  gpio_set_level(m->pin_step, 0);
  m->dir_cur = m->dir_req;
  return gpio_set_level(m->pin_dir, m->dir_cur);
}

esp_err_t drv8825_set_rate(drv8825_t *m, uint32_t steps_per_s) {
  if (steps_per_s < DRV8825_STEP_RATE_MIN || steps_per_s > DRV8825_STEP_RATE_MAX) {
    return ESP_ERR_INVALID_ARG;
  }
  m->half_us = half_period_us(steps_per_s);
  return ESP_OK;
}

void drv8825_set_dir_async(drv8825_t *m, int dir) {
  m->dir_req = dir ? 1 : 0;
  if (!m->active) {
    // Parado: no hay ISR que la aplique
    drv8825_set_dir(m, dir);
  }
}

int32_t drv8825_get_position(const drv8825_t *m) {
  return m->position;
}

bool drv8825_is_active(const drv8825_t *m) {
  return m->active;
}

int32_t drv8825_get_remaining(const drv8825_t *m) {
  return m->remaining;
}

int drv8825_get_limit_hit(const drv8825_t *m) {
  return m->lim_hit;
}
