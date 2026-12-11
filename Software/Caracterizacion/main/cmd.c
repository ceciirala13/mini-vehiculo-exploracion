/**
 * @file cmd.c
 * @brief Protocolo de texto con la PC (version de un motor de HOST_MCU/main/host_cmd.c).
 */

#include "cmd.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "app_config.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_test.h"
#include "params.h"
#include "pc_link.h"

#define MAX_TOK        8
#define PART_SAMPLES   32   // TESTDATA trabaja por partes de 32 muestras (8 por linea TD)
#define LINE_SAMPLES   8    // "u,cuentas,flags,ref" de hasta ~38 caracteres: entra en una linea de pc_printf

static volatile uint32_t s_stream_ms;     // 0 = apagado
static volatile uint32_t s_wd_ms;         // 0 = apagado
static volatile int64_t s_last_rx_us;
static volatile bool s_wd_tripped;

static const char *res_name(mt_result_t r) {
  switch (r) {
    case RES_OK: return "ok";
    case RES_CLIPPED: return "recortado";
    case RES_BUSY: return "busy";
    default: return "bad_arg";
  }
}

static void reply(const char *what, mt_result_t r) {
  if (r == RES_OK) {
    pc_printf("OK %s", what);
  } else if (r == RES_CLIPPED) {
    pc_printf("OK %s recortado", what);
  } else {
    pc_printf("ERR %s %s", what, res_name(r));
  }
}

// Numero con punto o coma decimal. false si no es un numero
static bool parse_num(const char *s, float *out) {
  char tmp[32];
  strlcpy(tmp, s, sizeof(tmp));
  for (char *p = tmp; *p; p++) {
    if (*p == ',') *p = '.';
  }
  char *end;
  const float v = strtof(tmp, &end);
  if (end == tmp || *end != '\0' || !isfinite(v)) {
    return false;
  }
  *out = v;
  return true;
}

static void print_status(void) {
  mt_status_t s;
  mt_status(&s);
  pc_printf("ST cnt=%ld deg=%.3f vel=%.1f u=%.2f ref=%.3f obj=%.3f vref=%.1f vobj=%.1f modo=%s test=%s "
            "test_tipo=%s test_id=%u test_n=%u test_marcas=%u test_motivo=%s test_dt=%u",
            (long)s.counts, s.deg, s.vel, s.u, s.ref, s.target, s.vref, s.vtarget, mt_mode_name(s.mode),
            mt_state_name(s.test_state), mt_test_name(s.test_type), s.test_id, s.test_n,
            s.test_marks, mt_reason_name(s.test_reason), s.test_dt_ms);
}

static void print_params(void) {
  char line[400];
  int len = snprintf(line, sizeof(line), "PRM");
  for (int i = 0; i < P_COUNT && len < (int)sizeof(line); i++) {
    len += snprintf(line + len, sizeof(line) - len, " %s=%g", prm_name((param_t)i),
                    (double)prm_get((param_t)i));
  }
  pc_printf("%s", line);
}

static void print_help(void) {
  pc_printf("# Caracterizacion del motor " TEST_MOTOR_NAME " (una orden por linea):");
  pc_printf("#  TEST <STEP|RAMP|CPR|PID_STEP|VEL_STEP> [a] [b] [c] [d]   0 o vacio = valor por defecto");
  pc_printf("#    STEP      u[%%] duracion[ms] recorrido_max[grados] 0=freno/1=libre");
  pc_printf("#    RAMP      u_max[%%] ms_por_1%% recorrido_max[grados]");
  pc_printf("#    CPR       u[%%] tiempo_max[s] recorrido_max[grados] marcas_para_terminar");
  pc_printf("#    PID_STEP  escalon[grados] duracion[ms] 1=con_perfil/0=escalon");
  pc_printf("#    VEL_STEP  velocidad[grados/s] duracion[ms] 1=con_rampa_VACC/0=escalon");
  pc_printf("#  VEL <grados/s>   control de velocidad continuo (0 = frenar)");
  pc_printf("#  TESTABORT   MARK   TESTDATA [parte_desde] [parte_hasta]   (lineas TD y TDEND)");
  pc_printf("#  PARAM <NOMBRE> <valor>   PARAMS   PARAMSAVE (NVS)");
  pc_printf("#  STOP   ZERO   STATUS   STREAM <hz> (0..%d)", STREAM_MAX_HZ);
  pc_printf("#  WATCHDOG <ms> (0 = apagado, 200..60000)   PING");
}

// "TD <primera> <n> u,cuentas,flags,ref ..." de a 8 y al final "TDEND id=.. tipo=.. dt=.. n=.. partes=.."
static void send_testdata(int from_part, int to_part) {
  mt_status_t st;
  mt_status(&st);
  if (st.test_state == TS_RUNNING) {
    pc_printf("ERR TESTDATA busy");
    return;
  }
  if (st.test_n == 0) {
    pc_printf("ERR TESTDATA sin_datos");
    return;
  }
  const int parts = (st.test_n + PART_SAMPLES - 1) / PART_SAMPLES;
  if (from_part < 0) from_part = 0;
  if (to_part < 0 || to_part >= parts) to_part = parts - 1;
  mt_sample_t s[LINE_SAMPLES];
  char line[LINE_SAMPLES * 40 + 32];
  for (int first = from_part * PART_SAMPLES; first < (to_part + 1) * PART_SAMPLES; first += LINE_SAMPLES) {
    uint16_t n = 0;
    if (mt_test_samples((uint16_t)first, LINE_SAMPLES, s, &n) != RES_OK || n == 0) {
      break;
    }
    int len = snprintf(line, sizeof(line), "TD %d %u", first, n);
    for (int k = 0; k < n; k++) {
      len += snprintf(line + len, sizeof(line) - len, " %d,%ld,%u,%ld", s[k].u_x100,
                      (long)s[k].counts, s[k].flags, (long)s[k].ref_x100);
    }
    pc_printf("%s", line);
  }
  pc_printf("TDEND id=%u junta=motor tipo=%s dt=%u n=%u partes=%d fallas=0", st.test_id,
            mt_test_name(st.test_type), st.test_dt_ms, st.test_n, parts);
}

static void on_line(char *line) {
  s_last_rx_us = esp_timer_get_time();
  s_wd_tripped = false;

  char *tok[MAX_TOK];
  int nt = 0;
  for (char *p = strtok(line, " \t"); p != NULL && nt < MAX_TOK; p = strtok(NULL, " \t")) {
    tok[nt++] = p;
  }
  if (nt == 0) {
    return;
  }
  for (char *p = tok[0]; *p; p++) {
    *p = (char)toupper((unsigned char)*p);
  }
  const char *c = tok[0];

  if (strcmp(c, "PING") == 0) {
    return;
  }
  if (strcmp(c, "HELP") == 0) {
    print_help();
  } else if (strcmp(c, "STATUS") == 0) {
    print_status();
  } else if (strcmp(c, "STREAM") == 0) {
    float hz;
    if (nt < 2 || !parse_num(tok[1], &hz) || hz < 0) {
      pc_printf("ERR STREAM bad_arg");
      return;
    }
    if (hz > STREAM_MAX_HZ) hz = STREAM_MAX_HZ;
    s_stream_ms = hz > 0 ? (uint32_t)(1000.0f / hz) : 0;
    pc_printf("OK STREAM");
  } else if (strcmp(c, "WATCHDOG") == 0) {
    float ms;
    if (nt < 2 || !parse_num(tok[1], &ms) || (ms != 0 && (ms < 200 || ms > 60000))) {
      pc_printf("ERR WATCHDOG bad_arg");
      return;
    }
    s_wd_ms = (uint32_t)ms;
    pc_printf("OK WATCHDOG");
  } else if (strcmp(c, "STOP") == 0) {
    mt_stop();
    pc_printf("OK STOP");
  } else if (strcmp(c, "VEL") == 0) {
    float v;
    if (nt < 2 || !parse_num(tok[1], &v)) {
      pc_printf("ERR VEL bad_arg");
      return;
    }
    reply("VEL", mt_set_vel(v));
  } else if (strcmp(c, "ZERO") == 0) {
    mt_zero();
    pc_printf("OK ZERO");
  } else if (strcmp(c, "PARAM") == 0) {
    param_t p;
    float v;
    if (nt < 3 || !prm_by_name(tok[1], &p) || !parse_num(tok[2], &v) || !prm_set(p, v)) {
      pc_printf("ERR PARAM bad_arg");
      return;
    }
    mt_params_changed(p);
    pc_printf("OK PARAM %s %g", prm_name(p), (double)prm_get(p));
  } else if (strcmp(c, "PARAMS") == 0) {
    print_params();
  } else if (strcmp(c, "PARAMSAVE") == 0) {
    if (prm_save() == ESP_OK) {
      pc_printf("OK PARAMSAVE");
    } else {
      pc_printf("ERR PARAMSAVE nvs");
    }
  } else if (strcmp(c, "TEST") == 0) {
    test_type_t t;
    float a[4] = { 0, 0, 0, 0 };
    if (nt < 2 || !mt_test_by_name(tok[1], &t)) {
      pc_printf("ERR TEST bad_arg");
      return;
    }
    for (int i = 0; i < 4 && 2 + i < nt; i++) {
      if (!parse_num(tok[2 + i], &a[i])) {
        pc_printf("ERR TEST bad_arg");
        return;
      }
    }
    reply("TEST", mt_test_start(t, a[0], a[1], a[2], a[3]));
  } else if (strcmp(c, "TESTABORT") == 0) {
    mt_test_abort(TR_USER);
    pc_printf("OK TESTABORT");
  } else if (strcmp(c, "MARK") == 0) {
    reply("MARK", mt_mark());
  } else if (strcmp(c, "TESTDATA") == 0) {
    float f = -1, t = -1;
    if (nt >= 2 && !parse_num(tok[1], &f)) f = -1;
    if (nt >= 3 && !parse_num(tok[2], &t)) t = -1;
    send_testdata((int)f, (int)t);
  } else {
    pc_printf("ERR %s desconocido", c);
  }
}

// Watchdog de la PC (se llama desde la tarea del enlace cada <= 100 ms)
static void on_idle(void) {
  const uint32_t wd = s_wd_ms;
  if (wd == 0 || s_wd_tripped) {
    return;
  }
  if ((esp_timer_get_time() - s_last_rx_us) / 1000 > wd) {
    s_wd_tripped = true;
    mt_pc_lost();
    pc_printf("EV MCU pc_timeout");
  }
}

static void stream_task(void *arg) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t since = 0;
  while (1) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    mt_event_t ev;
    while (mt_pop_event(&ev)) {
      static const char *names[] = { "test_done", "test_aborted", "done", "fault" };
      pc_printf("EV MCU %s", names[ev]);
    }
    since += 10;
    const uint32_t per = s_stream_ms;
    if (per > 0 && since >= per) {
      since = 0;
      print_status();
    }
  }
}

esp_err_t cmd_start(void) {
  s_last_rx_us = esp_timer_get_time();
  esp_err_t e = pc_link_start(on_line, on_idle);
  if (e != ESP_OK) {
    return e;
  }
  if (xTaskCreatePinnedToCore(stream_task, "stream", STREAM_TASK_STACK, NULL, STREAM_TASK_PRIO, NULL,
                              0) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
