/**
 * @file battery.c
 * @brief Battery voltage on ADC1 (see battery.h).
 *
 * ADC1 is used because ADC2 is shared with Wi-Fi on the ESP32-S3.
 * Each reading averages BAT_ADC_SAMPLES calibrated conversions (curve fitting
 * eFuse calibration), scales them by the divider ratio and trim, then goes
 * through an EMA filter.
 */

#include "battery.h"
#include "app_config.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "BATTERY";

typedef struct {
    const char         *name;
    gpio_num_t          pin;
    float               div_ratio;
    float               cal;
    float               v_empty;
    float               v_full;
    adc_channel_t       chan;
    adc_cali_handle_t   cali;       /* NULL -> uncalibrated fallback */
    bool                configured;
    bool                has_value;
    float               volt_filt;
} bat_channel_t;

static bat_channel_t s_ch[2] = {
    { .name = "motors", .pin = BAT_MOTORS_PIN, .div_ratio = BAT_MOTORS_DIV_RATIO, .cal = BAT_MOTORS_CAL,
      .v_empty = BAT_MOTORS_V_EMPTY, .v_full = BAT_MOTORS_V_FULL },
    { .name = "ctrl",   .pin = BAT_CTRL_PIN,   .div_ratio = BAT_CTRL_DIV_RATIO,   .cal = BAT_CTRL_CAL,
      .v_empty = BAT_CTRL_V_EMPTY,   .v_full = BAT_CTRL_V_FULL },
};

static adc_oneshot_unit_handle_t s_adc = NULL;
static SemaphoreHandle_t         s_lock = NULL;
static battery_state_t           s_state;

static float volt_to_pct(const bat_channel_t *c, float v)
{
    float pct = (v - c->v_empty) * 100.0f / (c->v_full - c->v_empty);
    if (pct < 0.0f)   pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    return pct;
}

static esp_err_t setup_channel(bat_channel_t *c)
{
    adc_unit_t unit;
    esp_err_t ret = adc_oneshot_io_to_channel(c->pin, &unit, &c->chan);
    if (ret != ESP_OK || unit != ADC_UNIT_1) {
        ESP_LOGE(TAG, "%s: GPIO%d is not an ADC1 pin", c->name, c->pin);
        return ESP_ERR_INVALID_ARG;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = BAT_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ret = adc_oneshot_config_channel(s_adc, c->chan, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "%s: channel config failed: %s", c->name, esp_err_to_name(ret));
        return ret;
    }

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .chan     = c->chan,
        .atten    = BAT_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &c->cali) != ESP_OK) {
        c->cali = NULL;
        ESP_LOGW(TAG, "%s: no eFuse calibration, using an approximate raw conversion", c->name);
    }

    c->configured = true;
    ESP_LOGI(TAG, "%s battery: GPIO%d (ADC1_CH%d), divider x%.2f, %.1f-%.1f V",
             c->name, c->pin, (int)c->chan, c->div_ratio, c->v_empty, c->v_full);
    return ESP_OK;
}

/* Averaged voltage at the ADC pin in mV, or -1 on error */
static int read_pin_mv(const bat_channel_t *c)
{
    int sum = 0, n = 0;
    for (int i = 0; i < BAT_ADC_SAMPLES; i++) {
        int mv;
        if (c->cali) {
            if (adc_oneshot_get_calibrated_result(s_adc, c->cali, c->chan, &mv) != ESP_OK) continue;
        } else {
            int raw;
            if (adc_oneshot_read(s_adc, c->chan, &raw) != ESP_OK) continue;
            mv = raw * 3100 / 4095;     /* rough full scale at 12 dB */
        }
        sum += mv;
        n++;
    }
    return (n > 0) ? (sum / n) : -1;
}

static void battery_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        battery_state_t next;
        battery_reading_t *out[2] = { &next.motors, &next.ctrl };
        memset(&next, 0, sizeof(next));

        for (int i = 0; i < 2; i++) {
            bat_channel_t *c = &s_ch[i];
            if (!c->configured) continue;

            int mv = read_pin_mv(c);
            if (mv < 0) continue;

            float v = (mv / 1000.0f) * c->div_ratio * c->cal;
            c->volt_filt = c->has_value ? c->volt_filt + BAT_FILTER_ALPHA * (v - c->volt_filt) : v;
            c->has_value = true;

            out[i]->ok      = true;
            out[i]->present = (c->volt_filt >= BAT_PRESENT_MIN_V);
            out[i]->volt   = c->volt_filt;
            out[i]->pct    = volt_to_pct(c, c->volt_filt);
            out[i]->adc_mv = mv;
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_state = next;
        xSemaphoreGive(s_lock);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_BAT_PERIOD_MS));
    }
}

esp_err_t battery_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;
    memset(&s_state, 0, sizeof(s_state));

    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ADC_UNIT_1 };
    esp_err_t ret = adc_oneshot_new_unit(&unit_cfg, &s_adc);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC1 init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    int configured = 0;
    for (int i = 0; i < 2; i++) {
        if (setup_channel(&s_ch[i]) == ESP_OK) configured++;
    }
    if (configured == 0) return ESP_FAIL;

    if (xTaskCreatePinnedToCore(battery_task, "battery", TASK_BAT_STACK, NULL,
                                TASK_BAT_PRIO, NULL, TASK_BAT_CORE) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void battery_get(battery_state_t *out)
{
    if (!s_lock) {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_state;
    xSemaphoreGive(s_lock);
}
