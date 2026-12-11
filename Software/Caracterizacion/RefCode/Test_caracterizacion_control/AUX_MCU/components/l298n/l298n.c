#include "l298n.h"

#define L298N_SPEED_MODE LEDC_LOW_SPEED_MODE
#define L298N_DUTY_MAX   ((1 << L298N_PWM_RES) - 1)

static esp_err_t set_duty(ledc_channel_t ch, uint32_t duty) {
  esp_err_t err = ledc_set_duty(L298N_SPEED_MODE, ch, duty);
  if (err != ESP_OK) {
    return err;
  }
  return ledc_update_duty(L298N_SPEED_MODE, ch);
}

static esp_err_t set_outputs(l298n_t *m, uint32_t duty_in1, uint32_t duty_in2) {
  esp_err_t err = set_duty(m->ch_in1, duty_in1);
  if (err != ESP_OK) {
    return err;
  }
  return set_duty(m->ch_in2, duty_in2);
}

esp_err_t l298n_init(l298n_t *m) {
  ledc_timer_config_t timer = {
    .speed_mode      = L298N_SPEED_MODE,
    .duty_resolution = L298N_PWM_RES,
    .timer_num       = m->timer_num,
    .freq_hz         = L298N_PWM_FREQ_HZ,
    .clk_cfg         = LEDC_AUTO_CLK,
  };
  esp_err_t err = ledc_timer_config(&timer);
  if (err != ESP_OK) {
    return err;
  }

  ledc_channel_config_t ch = {
    .speed_mode = L298N_SPEED_MODE,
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

  return l298n_stop(m);
}

esp_err_t l298n_set_speed(l298n_t *m, int speed) {
  if (speed > L298N_SPEED_MAX) {
    speed = L298N_SPEED_MAX;
  } else if (speed < -L298N_SPEED_MAX) {
    speed = -L298N_SPEED_MAX;
  }

  const int magnitude = speed < 0 ? -speed : speed;
  const uint32_t duty = (uint32_t)magnitude * L298N_DUTY_MAX / L298N_SPEED_MAX;

  if (speed > 0) {
    return set_outputs(m, duty, 0);   // Adelante: IN1 = PWM, IN2 = 0
  } else if (speed < 0) {
    return set_outputs(m, 0, duty);   // Atras: IN1 = 0, IN2 = PWM
  }
  return l298n_stop(m);
}

esp_err_t l298n_stop(l298n_t *m) {
  return set_outputs(m, 0, 0);
}
