/**
 * @file params.c
 * @brief Parametros del motor bajo prueba con respaldo en NVS (ver params.h).
 */

#include "params.h"

#include <math.h>
#include <strings.h>

#include "app_config.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "PARAMS";

#define NVS_NS  "motor"
#define NVS_KEY "prm_v2"   // v2: + VKP VKI VACC VEL_N

typedef struct {
  const char *name;
  float def, min, max;
} pdef_t;

static const pdef_t DEF[P_COUNT] = {
  [P_CPR]        = { "CPR",        DEF_CPR,         1.0f,     1e7f   },
  [P_GEAR]       = { "GEAR",       DEF_GEAR,        0.001f,   1000.0f },
  [P_ENC_SIGN]   = { "ENC_SIGN",   DEF_ENC_SIGN,    -1.0f,    1.0f   },
  [P_MOTOR_SIGN] = { "MOTOR_SIGN", DEF_MOTOR_SIGN,  -1.0f,    1.0f   },
  [P_KP]         = { "KP",         DEF_KP,          0.0f,     1000.0f },
  [P_KI]         = { "KI",         DEF_KI,          0.0f,     1000.0f },
  [P_KD]         = { "KD",         DEF_KD,          0.0f,     1000.0f },
  [P_U_MAX]      = { "U_MAX",      DEF_U_MAX,       0.0f,     100.0f },
  [P_DEADBAND]   = { "DEADBAND",   DEF_DEADBAND,    0.0f,     50.0f  },
  [P_TOL]        = { "TOL",        DEF_TOL,         0.0f,     360.0f },
  [P_VMAX]       = { "VMAX",       DEF_VMAX,        0.0f,     1e5f   },
  [P_ACCEL]      = { "ACCEL",      DEF_ACCEL,       0.0f,     1e6f   },
  [P_TEST_UCAP]  = { "TEST_UCAP",  DEF_TEST_UCAP,   0.0f,     100.0f },
  [P_SLEW]       = { "SLEW",       DEF_SLEW,        0.0f,     1e5f   },
  [P_SETTLE_MS]  = { "SETTLE_MS",  DEF_SETTLE_MS,   0.0f,     60000.0f },
  [P_STALL_U]    = { "STALL_U",    DEF_STALL_U,     0.0f,     100.0f },
  [P_KFF_V]      = { "KFF_V",      DEF_KFF_V,       0.0f,     100.0f },
  [P_KFF_A]      = { "KFF_A",      DEF_KFF_A,       0.0f,     100.0f },
  [P_VKP]        = { "VKP",        DEF_VKP,         0.0f,     100.0f },
  [P_VKI]        = { "VKI",        DEF_VKI,         0.0f,     1000.0f },
  [P_VACC]       = { "VACC",       DEF_VACC,        0.0f,     1e6f   },
  [P_VEL_N]      = { "VEL_N",      DEF_VEL_N,       1.0f,     VEL_N_MAX },
};

static float s_val[P_COUNT];

esp_err_t prm_init(void) {
  for (int i = 0; i < P_COUNT; i++) {
    s_val[i] = DEF[i].def;
  }
  esp_err_t e = nvs_flash_init();
  if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    e = nvs_flash_init();
  }
  if (e != ESP_OK) {
    ESP_LOGW(TAG, "NVS: %s (valores por defecto)", esp_err_to_name(e));
    return e;
  }
  nvs_handle_t h;
  if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
    ESP_LOGI(TAG, "Sin parametros guardados: valores por defecto");
    return ESP_OK;
  }
  float saved[P_COUNT];
  size_t len = sizeof(saved);
  if (nvs_get_blob(h, NVS_KEY, saved, &len) == ESP_OK && len == sizeof(saved)) {
    int n = 0;
    for (int i = 0; i < P_COUNT; i++) {
      if (isfinite(saved[i]) && saved[i] >= DEF[i].min && saved[i] <= DEF[i].max) {
        s_val[i] = saved[i];
        n++;
      }
    }
    ESP_LOGI(TAG, "%d parametros cargados de NVS", n);
  } else {
    ESP_LOGI(TAG, "Sin parametros guardados: valores por defecto");
  }
  nvs_close(h);
  return ESP_OK;
}

float prm_get(param_t p) {
  return (p >= 0 && p < P_COUNT) ? s_val[p] : 0.0f;
}

const char *prm_name(param_t p) {
  return (p >= 0 && p < P_COUNT) ? DEF[p].name : "?";
}

bool prm_by_name(const char *name, param_t *out) {
  for (int i = 0; i < P_COUNT; i++) {
    if (strcasecmp(name, DEF[i].name) == 0) {
      *out = (param_t)i;
      return true;
    }
  }
  return false;
}

bool prm_set(param_t p, float v) {
  if (p < 0 || p >= P_COUNT || !isfinite(v) || v < DEF[p].min || v > DEF[p].max) {
    return false;
  }
  if ((p == P_ENC_SIGN || p == P_MOTOR_SIGN)) {
    if (v == 0.0f) {
      return false;
    }
    v = v > 0.0f ? 1.0f : -1.0f;
  }
  if (p == P_VEL_N) {
    v = roundf(v);
  }
  s_val[p] = v;
  return true;
}

esp_err_t prm_save(void) {
  nvs_handle_t h;
  esp_err_t e = nvs_open(NVS_NS, NVS_READWRITE, &h);
  if (e != ESP_OK) {
    return e;
  }
  e = nvs_set_blob(h, NVS_KEY, s_val, sizeof(s_val));
  if (e == ESP_OK) {
    e = nvs_commit(h);
  }
  nvs_close(h);
  return e;
}
