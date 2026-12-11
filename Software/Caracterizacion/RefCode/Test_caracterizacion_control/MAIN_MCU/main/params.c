#include "params.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "main_config.h"

static const char *TAG = "prm";

#define NVS_NS     "r1prm"
#define NVS_KEY    "v4"
#define PRM_MAGIC  0x52310004u

// Cantidad de parametros antes de agregar KFF_V / KFF_A (para leer lo guardado con la version anterior)
#define PRM_COUNT_OLD R1_P_KFF_V

// Indice local: 0 = base, 1 = hombro, 2 = codo
#define NJ 3

typedef struct {
  uint32_t magic;
  float v[NJ][R1_P_COUNT];
} blob_t;

static blob_t P;

static int idx(r1_joint_t j) {
  switch (j) {
    case R1_J_BASE:     return 0;
    case R1_J_SHOULDER: return 1;
    case R1_J_ELBOW:    return 2;
    default:            return -1;
  }
}

static void defaults_dc(float *v, float cpr, float gear, int enc, int mot) {
  v[R1_P_CPR] = cpr;
  v[R1_P_GEAR] = gear;
  v[R1_P_ENC_SIGN] = (float)enc;
  v[R1_P_MOTOR_SIGN] = (float)mot;
  v[R1_P_KP] = DC_KP_DEFAULT;
  v[R1_P_KI] = DC_KI_DEFAULT;
  v[R1_P_KD] = DC_KD_DEFAULT;
  v[R1_P_U_MAX] = DC_U_MAX_DEFAULT;
  v[R1_P_DEADBAND] = DC_DEADBAND_DEFAULT;
  v[R1_P_TOL] = DC_TOL_DEFAULT;
  v[R1_P_VMAX] = DC_VMAX_DEFAULT;
  v[R1_P_ACCEL] = DC_ACCEL_DEFAULT;
  v[R1_P_GRAV] = 0.0f;
  v[R1_P_GRAV_OFS] = 0.0f;
  v[R1_P_TEST_UCAP] = DC_TEST_UCAP_DEFAULT;
  v[R1_P_SLEW] = DC_SLEW_DEFAULT;
  v[R1_P_HOLD_LINK] = DC_HOLD_LINK_DEFAULT;
  v[R1_P_SETTLE_MS] = DC_SETTLE_MS_DEFAULT;
  v[R1_P_STALL_U] = DC_STALL_U_DEFAULT;
  v[R1_P_FC_STOP] = DC_FC_STOP_DEFAULT;
  v[R1_P_KFF_V] = DC_KFF_V_DEFAULT;
  v[R1_P_KFF_A] = DC_KFF_A_DEFAULT;
}

static void load_defaults(void) {
  memset(&P, 0, sizeof(P));
  P.magic = PRM_MAGIC;
  defaults_dc(P.v[0], BASE_CPR, BASE_GEAR_RATIO, BASE_ENC_SIGN, BASE_MOTOR_SIGN);
  defaults_dc(P.v[1], SHOULDER_CPR, SHOULDER_GEAR_RATIO, SHOULDER_ENC_SIGN, SHOULDER_MOTOR_SIGN);
  P.v[2][R1_P_GEAR] = ELBOW_GEAR_RATIO;
}

esp_err_t prm_init(void) {
  load_defaults();
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    err = nvs_flash_init();
  }
  if (err != ESP_OK) {
    return err;
  }
  nvs_handle_t h;
  if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
    ESP_LOGI(TAG, "Sin parametros guardados: valores de main_config.h");
    return ESP_OK;
  }
  blob_t b;
  size_t len = sizeof(b);
  err = nvs_get_blob(h, NVS_KEY, &b, &len);
  nvs_close(h);
  if (err == ESP_OK && len == sizeof(b) && b.magic == PRM_MAGIC) {
    P = b;
    ESP_LOGI(TAG, "Parametros cargados de NVS");
  } else if (err == ESP_OK && len == sizeof(uint32_t) + sizeof(float) * NJ * PRM_COUNT_OLD &&
             b.magic == PRM_MAGIC) {
    // Blob anterior a KFF_V / KFF_A: se copian los parametros que ya existian
    const float *old = (const float *)((const uint8_t *)&b + sizeof(uint32_t));
    for (int i = 0; i < NJ; i++) {
      memcpy(P.v[i], old + i * PRM_COUNT_OLD, sizeof(float) * PRM_COUNT_OLD);
    }
    ESP_LOGI(TAG, "Parametros cargados de NVS (formato anterior, KFF_V / KFF_A por defecto)");
  } else {
    ESP_LOGW(TAG, "Parametros de NVS invalidos o de otra version: valores por defecto");
  }
  ESP_LOGI(TAG, "base: CPR %.1f gear %.3f | hombro: CPR %.1f gear %.3f | codo: gear %.3f",
           P.v[0][R1_P_CPR], P.v[0][R1_P_GEAR], P.v[1][R1_P_CPR], P.v[1][R1_P_GEAR],
           P.v[2][R1_P_GEAR]);
  return ESP_OK;
}

float prm_get(r1_joint_t j, r1_param_t p) {
  const int i = idx(j);
  if (i < 0 || (unsigned)p >= R1_P_COUNT) {
    return 0.0f;
  }
  return P.v[i][p];
}

r1_result_t prm_set(r1_joint_t j, r1_param_t p, float v) {
  const int i = idx(j);
  if (i < 0 || (unsigned)p >= R1_P_COUNT || !isfinite(v)) {
    return R1_RES_BAD_ARG;
  }
  if (i == 2 && p != R1_P_GEAR) {
    return R1_RES_BAD_ARG;   // El codo solo tiene GEAR
  }
  if (i < 2 && p == R1_P_MM_PER_REV) {
    return R1_RES_BAD_ARG;
  }
  r1_result_t res = R1_RES_OK;
  switch (p) {
    case R1_P_CPR:
    case R1_P_GEAR:
      if (!(v > 0.0f)) {
        return R1_RES_BAD_ARG;
      }
      break;
    case R1_P_ENC_SIGN:
    case R1_P_MOTOR_SIGN:
      if (v != 1.0f && v != -1.0f) {
        return R1_RES_BAD_ARG;
      }
      break;
    case R1_P_U_MAX:
    case R1_P_TEST_UCAP:
    case R1_P_STALL_U:
    case R1_P_DEADBAND:
    case R1_P_GRAV:
      if (v < 0.0f || v > 100.0f) {
        v = v < 0.0f ? 0.0f : 100.0f;
        res = R1_RES_CLIPPED;
      }
      if (p == R1_P_U_MAX && v > DC_DUTY_MAX_PCT) {
        v = DC_DUTY_MAX_PCT;
        res = R1_RES_CLIPPED;
      }
      break;
    case R1_P_HOLD_LINK:
    case R1_P_FC_STOP:
      v = v != 0.0f ? 1.0f : 0.0f;
      break;
    case R1_P_KP:
    case R1_P_KI:
    case R1_P_KD:
    case R1_P_TOL:
    case R1_P_VMAX:
    case R1_P_ACCEL:
    case R1_P_SLEW:
    case R1_P_SETTLE_MS:
    case R1_P_KFF_V:
    case R1_P_KFF_A:
      if (v < 0.0f) {
        return R1_RES_BAD_ARG;
      }
      break;
    default:
      break;
  }
  P.v[i][p] = v;
  ESP_LOGI(TAG, "%s %s = %g", r1_joint_name(j), r1_param_name(p), v);
  return res;
}

esp_err_t prm_save(void) {
  nvs_handle_t h;
  esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
  if (err != ESP_OK) {
    return err;
  }
  err = nvs_set_blob(h, NVS_KEY, &P, sizeof(P));
  if (err == ESP_OK) {
    err = nvs_commit(h);
  }
  nvs_close(h);
  ESP_LOGI(TAG, "Guardar en NVS: %s", esp_err_to_name(err));
  return err;
}
