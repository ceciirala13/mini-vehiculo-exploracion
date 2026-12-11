#include "drv8874.h"

#define DRV8874_SPEED_MODE LEDC_LOW_SPEED_MODE
#define DRV8874_DUTY_MAX   ((1 << DRV8874_PWM_RES) - 1)

static esp_err_t set_duty(ledc_channel_t ch, uint32_t duty) {
  esp_err_t err = ledc_set_duty(DRV8874_SPEED_MODE, ch, duty);
  if (err != ESP_OK) {
    return err;
  }
  return ledc_update_duty(DRV8874_SPEED_MODE, ch);
}

static esp_err_t set_outputs(drv8874_t *m, uint32_t duty_in1, uint32_t duty_in2) {
  esp_err_t err = set_duty(m->ch_in1, duty_in1);
  if (err != ESP_OK) {
    return err;
  }
  return set_duty(m->ch_in2, duty_in2);
}

esp_err_t drv8874_init(drv8874_t *m) {
  esp_err_t err;

  // El DRV8874 latchea PMODE al despertar: debe estar en High para el modo PWM
  if (m->pin_pmode != GPIO_NUM_NC) {
    gpio_reset_pin(m->pin_pmode);
    gpio_set_direction(m->pin_pmode, GPIO_MODE_OUTPUT);
    gpio_set_level(m->pin_pmode, 1);
  }

  ledc_timer_config_t timer = {
    .speed_mode      = DRV8874_SPEED_MODE,
    .duty_resolution = DRV8874_PWM_RES,
    .timer_num       = m->timer_num,
    .freq_hz         = DRV8874_PWM_FREQ_HZ,
    .clk_cfg         = LEDC_AUTO_CLK,
  };
  err = ledc_timer_config(&timer);
  if (err != ESP_OK) {
    return err;
  }

  ledc_channel_config_t ch = {
    .speed_mode = DRV8874_SPEED_MODE,
    .timer_sel  = m->timer_num,
    .intr_type  = LEDC_INTR_DISABLE,
    .duty       = 0,
    .hpoint     = 0,
  };

  ch.gpio_num = m->pin_in1;
  ch.channel = m->ch_in1;
  err = ledc_channel_config(&ch);
  if (err != ESP_OK) {
    return err;
  }

  ch.gpio_num = m->pin_in2;
  ch.channel = m->ch_in2;
  err = ledc_channel_config(&ch);
  if (err != ESP_OK) {
    return err;
  }

  return drv8874_set_speed(m, 0);
}

esp_err_t drv8874_set_speed(drv8874_t *m, int speed) {
  if (speed > DRV8874_SPEED_MAX) {
    speed = DRV8874_SPEED_MAX;
  } else if (speed < -DRV8874_SPEED_MAX) {
    speed = -DRV8874_SPEED_MAX;
  }

  int magnitude = speed < 0 ? -speed : speed;
  uint32_t duty = (uint32_t)magnitude * DRV8874_DUTY_MAX / DRV8874_SPEED_MAX;

  if (speed > 0) {
    // Adelante: IN1 = PWM, IN2 = 0 (alterna forward / coast)
    return set_outputs(m, duty, 0);
  } else if (speed < 0) {
    // Atras: IN1 = 0, IN2 = PWM (alterna reverse / coast)
    return set_outputs(m, 0, duty);
  }
  // Coast: IN1 = IN2 = 0 (H-bridge en Hi-Z)
  return set_outputs(m, 0, 0);
}

esp_err_t drv8874_set_pct(drv8874_t *m, float pct) {
  if (!(pct == pct)) {   // NaN
    pct = 0.0f;
  }
  if (pct > 100.0f) {
    pct = 100.0f;
  } else if (pct < -100.0f) {
    pct = -100.0f;
  }
  const float mag = pct < 0.0f ? -pct : pct;
  const uint32_t duty = (uint32_t)(mag * DRV8874_DUTY_MAX / 100.0f + 0.5f);
  if (pct > 0.0f) {
    return set_outputs(m, duty, 0);
  } else if (pct < 0.0f) {
    return set_outputs(m, 0, duty);
  }
  return set_outputs(m, 0, 0);
}

esp_err_t drv8874_brake(drv8874_t *m) {
  return set_outputs(m, DRV8874_DUTY_MAX, DRV8874_DUTY_MAX);
}
