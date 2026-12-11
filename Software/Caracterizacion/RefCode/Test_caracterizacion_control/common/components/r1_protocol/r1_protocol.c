#include "r1_protocol.h"

#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"

static const char *TAG = "r1";

void r1_hdr_init(r1_hdr_t *h, r1_msg_type_t type, uint8_t seq) {
  h->magic = R1_PROTO_MAGIC;
  h->version = R1_PROTO_VERSION;
  h->type = (uint8_t)type;
  h->seq = seq;
}

size_t r1_msg_len(uint8_t type) {
  switch (type) {
    case R1_MSG_HEARTBEAT:   return sizeof(r1_heartbeat_t);
    case R1_MSG_ACK:         return sizeof(r1_ack_t);
    case R1_MSG_CMD:         return sizeof(r1_cmd_msg_t);
    case R1_MSG_MAIN_STATUS: return sizeof(r1_main_status_t);
    case R1_MSG_AUX_STATUS:  return sizeof(r1_aux_status_t);
    case R1_MSG_TEST_CHUNK:  return sizeof(r1_test_chunk_t);
    default:                 return 0;
  }
}

uint8_t r1_msg_check(const void *data, size_t len) {
  if (data == NULL || len < sizeof(r1_hdr_t)) {
    return 0;
  }
  const r1_hdr_t *h = (const r1_hdr_t *)data;
  if (h->magic != R1_PROTO_MAGIC || h->version != R1_PROTO_VERSION) {
    return 0;
  }
  const size_t expected = r1_msg_len(h->type);
  if (expected == 0 || expected != len) {
    return 0;
  }
  return h->type;
}

void r1_node_mac(r1_node_t node, uint8_t mac[6]) {
  static const uint8_t macs[R1_NODE_COUNT][6] = { R1_MAC_HOST, R1_MAC_MAIN, R1_MAC_AUX };
  if ((unsigned)node >= R1_NODE_COUNT) {
    memset(mac, 0xFF, 6);
    return;
  }
  memcpy(mac, macs[node], 6);
}

bool r1_mac_is_set(const uint8_t mac[6]) {
  for (int i = 0; i < 6; i++) {
    if (mac[i] != 0xFF) {
      return true;
    }
  }
  return false;
}

void r1_log_own_mac(const char *node_name) {
  uint8_t mac[6];
  if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
    ESP_LOGW(TAG, "No se pudo leer la MAC");
    return;
  }
  ESP_LOGI(TAG, "MAC STA de %s: " MACSTR "  ->  { 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X }",
           node_name, MAC2STR(mac), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool r1_clamp(const r1_limit_t *lim, float *v) {
  if (*v < lim->min) {
    *v = lim->min;
    return true;
  }
  if (*v > lim->max) {
    *v = lim->max;
    return true;
  }
  return false;
}

const char *r1_joint_name(r1_joint_t j) {
  switch (j) {
    case R1_J_CART:     return "carrito";
    case R1_J_BASE:     return "base";
    case R1_J_SHOULDER: return "hombro";
    case R1_J_ELBOW:    return "codo";
    default:            return "?";
  }
}

const char *r1_result_name(r1_result_t r) {
  switch (r) {
    case R1_RES_OK:      return "ok";
    case R1_RES_BAD_MSG: return "bad_msg";
    case R1_RES_BAD_ARG: return "bad_arg";
    case R1_RES_NO_REF:  return "no_ref";
    case R1_RES_BUSY:    return "busy";
    case R1_RES_CLIPPED: return "clipped";
    case R1_RES_LIMIT:   return "limit";
    case R1_RES_TIMEOUT: return "timeout";
  }
  return "?";
}

const char *r1_main_event_name(r1_main_event_t e) {
  switch (e) {
    case R1_MAIN_EV_NONE:           return "none";
    case R1_MAIN_EV_ELBOW_DONE:     return "elbow_done";
    case R1_MAIN_EV_STOPPED:        return "stopped";
    case R1_MAIN_EV_ZERO_OK:        return "zero_ok";
    case R1_MAIN_EV_LIMIT_BASE:     return "limit_base";
    case R1_MAIN_EV_LIMIT_SHOULDER: return "limit_shoulder";
    case R1_MAIN_EV_LIMIT_ELBOW:    return "limit_elbow";
    case R1_MAIN_EV_LINK_LOST:      return "link_lost";
    case R1_MAIN_EV_LINK_OK:        return "link_ok";
    case R1_MAIN_EV_TEST_DONE:      return "test_done";
    case R1_MAIN_EV_TEST_ABORTED:   return "test_aborted";
    case R1_MAIN_EV_DONE_BASE:      return "done_base";
    case R1_MAIN_EV_DONE_SHOULDER:  return "done_shoulder";
    case R1_MAIN_EV_FAULT_BASE:     return "fault_base";
    case R1_MAIN_EV_FAULT_SHOULDER: return "fault_shoulder";
    case R1_MAIN_EV_SEEK_DONE:      return "seek_done";
    case R1_MAIN_EV_SEEK_FAIL:      return "seek_fail";
  }
  return "?";
}

const char *r1_aux_event_name(r1_aux_event_t e) {
  switch (e) {
    case R1_AUX_EV_NONE:         return "none";
    case R1_AUX_EV_DONE:         return "done";
    case R1_AUX_EV_STOPPED:      return "stopped";
    case R1_AUX_EV_LIMIT_FC1:    return "limit_fc1";
    case R1_AUX_EV_LIMIT_FC2:    return "limit_fc2";
    case R1_AUX_EV_DIR_INVERTED: return "dir_inverted";
    case R1_AUX_EV_SOFT_LIMIT:   return "soft_limit";
    case R1_AUX_EV_NO_REF:       return "no_ref";
    case R1_AUX_EV_HOME_OK:      return "home_ok";
    case R1_AUX_EV_HOME_FAIL:    return "home_fail";
    case R1_AUX_EV_JOG_TIMEOUT:  return "jog_timeout";
    case R1_AUX_EV_LINK_LOST:    return "link_lost";
    case R1_AUX_EV_LINK_OK:      return "link_ok";
    case R1_AUX_EV_SEEK_DONE:    return "seek_done";
    case R1_AUX_EV_SEEK_FAIL:    return "seek_fail";
  }
  return "?";
}

static const char *const param_names[R1_P_COUNT] = {
  [R1_P_CPR] = "CPR",           [R1_P_GEAR] = "GEAR",         [R1_P_ENC_SIGN] = "ENC_SIGN",
  [R1_P_MOTOR_SIGN] = "MOTOR_SIGN", [R1_P_KP] = "KP",         [R1_P_KI] = "KI",
  [R1_P_KD] = "KD",             [R1_P_U_MAX] = "U_MAX",       [R1_P_DEADBAND] = "DEADBAND",
  [R1_P_TOL] = "TOL",           [R1_P_VMAX] = "VMAX",         [R1_P_ACCEL] = "ACCEL",
  [R1_P_GRAV] = "GRAV",         [R1_P_GRAV_OFS] = "GRAV_OFS", [R1_P_TEST_UCAP] = "TEST_UCAP",
  [R1_P_SLEW] = "SLEW",         [R1_P_HOLD_LINK] = "HOLD_LINK", [R1_P_SETTLE_MS] = "SETTLE_MS",
  [R1_P_STALL_U] = "STALL_U",   [R1_P_FC_STOP] = "FC_STOP",   [R1_P_MM_PER_REV] = "MM_PER_REV",
  [R1_P_KFF_V] = "KFF_V",       [R1_P_KFF_A] = "KFF_A",
};

const char *r1_param_name(r1_param_t p) {
  return (unsigned)p < R1_P_COUNT ? param_names[p] : "?";
}

int r1_param_from_name(const char *name) {
  for (int i = 0; i < R1_P_COUNT; i++) {
    if (name != NULL && strcmp(name, param_names[i]) == 0) {
      return i;
    }
  }
  return -1;
}

static const char *const test_names[R1_TEST_COUNT] = {
  [R1_TEST_NONE] = "NONE", [R1_TEST_DIR] = "DIR",   [R1_TEST_RAMP] = "RAMP",
  [R1_TEST_VELMAP] = "VELMAP", [R1_TEST_STEP] = "STEP", [R1_TEST_CPR] = "CPR",
  [R1_TEST_PID_STEP] = "PID_STEP",
};

const char *r1_test_name(r1_test_t t) {
  return (unsigned)t < R1_TEST_COUNT ? test_names[t] : "?";
}

int r1_test_from_name(const char *name) {
  for (int i = 1; i < R1_TEST_COUNT; i++) {
    if (name != NULL && strcmp(name, test_names[i]) == 0) {
      return i;
    }
  }
  return -1;
}

const char *r1_test_state_name(r1_test_state_t s) {
  switch (s) {
    case R1_TS_IDLE:    return "idle";
    case R1_TS_RUNNING: return "running";
    case R1_TS_DONE:    return "done";
    case R1_TS_ABORTED: return "aborted";
  }
  return "?";
}

const char *r1_test_reason_name(r1_test_reason_t r) {
  switch (r) {
    case R1_TR_NONE:   return "none";
    case R1_TR_USER:   return "user";
    case R1_TR_STOP:   return "stop";
    case R1_TR_LINK:   return "link";
    case R1_TR_FC:     return "fc";
    case R1_TR_TRAVEL: return "travel";
    case R1_TR_STALL:  return "stall";
    case R1_TR_LIMIT:  return "limit";
    case R1_TR_FULL:   return "full";
    case R1_TR_MARKS:  return "marks";
  }
  return "?";
}

const char *r1_dc_mode_name(r1_dc_mode_t m) {
  switch (m) {
    case R1_DC_IDLE: return "idle";
    case R1_DC_OPEN: return "open";
    case R1_DC_TEST: return "test";
    case R1_DC_POS:  return "pos";
  }
  return "?";
}
