#include "host_cmd.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "host_link.h"
#include "pc_serial.h"
#include "r1_protocol.h"

#define MAX_TOK 8

// Limites vigentes (los de r1_protocol.h hasta que la PC mande LIMIT)
static r1_limit_t limits[R1_J_COUNT] = R1_LIMITS_DEFAULT;

// Watchdog de la PC: con WATCHDOG <ms> activo, si no llega ninguna linea en ese tiempo se manda
// STOP a MAIN y AUX (una vez, hasta la proxima linea). La interfaz grafica manda PING cada 300 ms
static uint32_t wd_ms;
static TickType_t last_line;
static bool wd_tripped;

static const char *joint_label[R1_J_COUNT] = { "CARRITO", "BASE", "HOMBRO", "CODO" };

static bool parse_num(const char *s, float *out) {
  if (s == NULL) {
    return false;
  }
  char *end = NULL;
  const float v = strtof(s, &end);
  if (end == s || *end != '\0' || !isfinite(v)) {
    return false;
  }
  *out = v;
  return true;
}

// "0"/"1", "ON"/"OFF"
static bool parse_onoff(const char *s, float *out) {
  if (s == NULL) {
    return false;
  }
  if (!strcmp(s, "1") || !strcmp(s, "ON")) {
    *out = 1.0f;
    return true;
  }
  if (!strcmp(s, "0") || !strcmp(s, "OFF")) {
    *out = 0.0f;
    return true;
  }
  return false;
}

static int parse_joint(const char *s) {
  if (s == NULL) {
    return -1;
  }
  if (!strcmp(s, "CARRITO") || !strcmp(s, "CARRO")) return R1_J_CART;
  if (!strcmp(s, "BASE")) return R1_J_BASE;
  if (!strcmp(s, "HOMBRO")) return R1_J_SHOULDER;
  if (!strcmp(s, "CODO")) return R1_J_ELBOW;
  return -1;
}

static r1_node_t node_of(int joint) {
  return joint == R1_J_CART ? R1_NODE_AUX : R1_NODE_MAIN;
}

// Responde segun el resultado del nodo
static void reply(const char *what, r1_result_t r) {
  if (r == R1_RES_OK) {
    pc_printf("OK %s", what);
  } else if (r == R1_RES_CLIPPED) {
    pc_printf("OK %s recortado", what);
  } else {
    pc_printf("ERR %s %s", what, r1_result_name(r));
  }
}

static void both(const char *what, r1_cmd_t cmd) {
  const r1_result_t rm = host_send_cmd(R1_NODE_MAIN, cmd, 0, 0, 0);
  const r1_result_t ra = host_send_cmd(R1_NODE_AUX, cmd, 0, 0, 0);
  if (rm == R1_RES_OK && ra == R1_RES_OK) {
    pc_printf("OK %s", what);
  } else {
    pc_printf("ERR %s main=%s aux=%s", what, r1_result_name(rm), r1_result_name(ra));
  }
}

static bool in_limits(int j, float v) {
  if (v < limits[j].min || v > limits[j].max) {
    pc_printf("ERR %s fuera_de_limite %.1f..%.1f", joint_label[j], limits[j].min, limits[j].max);
    return false;
  }
  return true;
}

static void help(void) {
  pc_printf("# Comandos (una orden por linea):");
  pc_printf("#  ZERO                      fija el cero de todo el conjunto en la posicion actual");
  pc_printf("#  STOP                      detiene todo (la bomba no cambia)");
  pc_printf("#  RUN <junta> <vel>        encender con sentido (signo) y velocidad; 0 = apagar");
  pc_printf("#                           BASE/HOMBRO: %% PWM, CODO: grados/s, CARRITO: mm/s");
  pc_printf("#  BASE <pwm%%>  HOMBRO <pwm%%>  lazo abierto, -100..100, 0 = frenar");
  pc_printf("#  CODO <grados>             posicion absoluta (requiere ZERO)");
  pc_printf("#  CODO REL <grados>         movimiento relativo");
  pc_printf("#  CARRITO <mm>              posicion absoluta (requiere ZERO)");
  pc_printf("#  CARRITO REL <mm>          movimiento relativo");
  pc_printf("#  VEL CODO <grados/s>   VEL CARRITO <mm/s>");
  pc_printf("#  TOOL 0|1   PUMP 0|1");
  pc_printf("#  LIMIT <junta> <min> <max>   LIMITS");
  pc_printf("#  STATUS   STREAM <hz> (0 = apagado, max 20)   HELP");
  pc_printf("#  WATCHDOG <ms>  STOP si la PC no manda nada en ese tiempo (0 = apagado)   PING");
  pc_printf("# Caracterizacion y control (v4):");
  pc_printf("#  POS <BASE|HOMBRO> <grados>        PID a posicion absoluta (requiere ZERO)");
  pc_printf("#  POS <BASE|HOMBRO> REL <grados>    PID relativo");
  pc_printf("#  PID <BASE|HOMBRO> <kp> <ki> <kd>");
  pc_printf("#  PARAM <junta> <NOMBRE> <valor>    (CPR GEAR ENC_SIGN MOTOR_SIGN KP KI KD U_MAX ...)");
  pc_printf("#  PARAMSAVE                         guarda los parametros en NVS (MAIN y AUX)");
  pc_printf("#  TEST <BASE|HOMBRO> <DIR|RAMP|VELMAP|STEP|CPR|PID_STEP> [a] [b] [c] [d]");
  pc_printf("#  TESTABORT   MARK   TESTDATA [desde] [hasta]   (lineas TD y TDEND)");
  pc_printf("#  SEEK <CODO|CARRITO> <vel con signo> [maximo]   gira hasta el FC");
}

// Descarga las muestras de la ultima prueba: "TD <parte> <n> u,cuentas,flags ..." (16 por linea)
// y al final "TDEND id=.. junta=.. tipo=.. dt=.. n=.. partes=.. fallas=.."
static void test_data(int from, int to) {
  r1_main_status_t st;
  host_get_main_status(&st);
  if (st.test_state == R1_TS_RUNNING) {
    pc_printf("ERR TESTDATA busy");
    return;
  }
  if (st.test_n == 0) {
    pc_printf("ERR TESTDATA sin_datos");
    return;
  }
  const int parts = (st.test_n + R1_CHUNK_SAMPLES - 1) / R1_CHUNK_SAMPLES;
  if (from < 0) from = 0;
  if (to < 0 || to >= parts) to = parts - 1;
  int fails = 0;
  static r1_test_chunk_t ch;
  char line[16 * 24 + 32];
  for (int i = from; i <= to; i++) {
    const r1_result_t r = host_fetch_chunk((uint16_t)i, &ch);
    if (r != R1_RES_OK) {
      pc_printf("TDERR %d %s", i, r1_result_name(r));
      fails++;
      continue;
    }
    for (int half = 0; half < 2; half++) {
      const int a = half * 16;
      const int b = ch.n < a + 16 ? ch.n : a + 16;
      if (a >= b) {
        break;
      }
      int len = snprintf(line, sizeof(line), "TD %d %d", i * R1_CHUNK_SAMPLES + a, b - a);
      for (int k = a; k < b && len < (int)sizeof(line) - 24; k++) {
        len += snprintf(line + len, sizeof(line) - len, " %d,%ld,%u", ch.s[k].u_x100,
                        (long)ch.s[k].counts, ch.s[k].flags);
      }
      pc_printf("%s", line);
    }
  }
  pc_printf("TDEND id=%u junta=%s tipo=%s dt=%u n=%u partes=%d fallas=%d", ch.test_id,
            r1_joint_name((r1_joint_t)st.test_joint), r1_test_name((r1_test_t)st.test_type),
            st.test_dt_ms, st.test_n, parts, fails);
}

void host_cmd_idle(void) {
  if (wd_ms == 0 || wd_tripped || xTaskGetTickCount() - last_line < pdMS_TO_TICKS(wd_ms)) {
    return;
  }
  wd_tripped = true;
  host_send_cmd(R1_NODE_MAIN, R1_CMD_STOP_ALL, 0, 0, 0);
  host_send_cmd(R1_NODE_AUX, R1_CMD_STOP_ALL, 0, 0, 0);
  pc_printf("EV HOST pc_timeout");
}

void host_cmd_line(char *line) {
  last_line = xTaskGetTickCount();
  wd_tripped = false;
  // Mayusculas y tokens
  for (char *p = line; *p; p++) {
    *p = (char)toupper((unsigned char)*p);
  }
  char *tok[MAX_TOK] = { 0 };
  int nt = 0;
  char *save = NULL;
  for (char *t = strtok_r(line, " \t,", &save); t && nt < MAX_TOK; t = strtok_r(NULL, " \t,", &save)) {
    tok[nt++] = t;
  }
  if (nt == 0) {
    return;
  }
  const char *cmd = tok[0];
  float v, v2;

  if (!strcmp(cmd, "PING")) {
    // Solo mantiene vivo el watchdog; sin respuesta

  } else if (!strcmp(cmd, "WATCHDOG")) {
    if (!parse_num(tok[1], &v) || v < 0.0f || (v > 0.0f && v < 200.0f) || v > 60000.0f) {
      pc_printf("ERR WATCHDOG uso: WATCHDOG <ms> (0 = apagado, 200..60000)");
      return;
    }
    wd_ms = (uint32_t)v;
    pc_printf("OK WATCHDOG");

  } else if (!strcmp(cmd, "HELP") || !strcmp(cmd, "?")) {
    help();

  } else if (!strcmp(cmd, "STATUS")) {
    host_print_status();

  } else if (!strcmp(cmd, "STREAM")) {
    if (!parse_num(tok[1], &v)) {
      pc_printf("ERR STREAM uso: STREAM <hz>");
      return;
    }
    host_set_stream_hz((int)v);
    pc_printf("OK STREAM");

  } else if (!strcmp(cmd, "ZERO")) {
    both("ZERO", R1_CMD_ZERO);

  } else if (!strcmp(cmd, "STOP")) {
    both("STOP", R1_CMD_STOP_ALL);

  } else if (!strcmp(cmd, "BASE") || !strcmp(cmd, "HOMBRO")) {
    if (!parse_num(tok[1], &v) || v < -100.0f || v > 100.0f) {
      pc_printf("ERR %s uso: %s <pwm%% -100..100>", cmd, cmd);
      return;
    }
    const r1_joint_t j = cmd[0] == 'B' ? R1_J_BASE : R1_J_SHOULDER;
    reply(cmd, host_send_cmd(R1_NODE_MAIN, R1_CMD_DC_DUTY, j, v, 0));

  } else if (!strcmp(cmd, "CODO") || !strcmp(cmd, "CARRITO") || !strcmp(cmd, "CARRO")) {
    const int j = parse_joint(cmd);
    const bool rel = tok[1] && !strcmp(tok[1], "REL");
    if (!parse_num(rel ? tok[2] : tok[1], &v)) {
      pc_printf("ERR %s uso: %s <valor> | %s REL <delta>", joint_label[j], joint_label[j],
                joint_label[j]);
      return;
    }
    if (!rel && !in_limits(j, v)) {
      return;
    }
    r1_cmd_t c;
    if (j == R1_J_ELBOW) {
      c = rel ? R1_CMD_ELBOW_REL : R1_CMD_ELBOW_MOVE;
    } else {
      c = rel ? R1_CMD_CART_REL : R1_CMD_CART_MOVE;
    }
    reply(joint_label[j], host_send_cmd(node_of(j), c, (r1_joint_t)j, v, 0));

  } else if (!strcmp(cmd, "RUN")) {
    // Encendido / apagado de un motor con sentido y velocidad (0 = apagar)
    const int j = parse_joint(tok[1]);
    if (j < 0 || !parse_num(tok[2], &v)) {
      pc_printf("ERR RUN uso: RUN <CARRITO|BASE|HOMBRO|CODO> <velocidad con signo> (0 = apagar)");
      return;
    }
    if (j == R1_J_BASE || j == R1_J_SHOULDER) {
      if (v < -100.0f || v > 100.0f) {
        pc_printf("ERR RUN %s: %% de PWM -100..100", joint_label[j]);
        return;
      }
      reply("RUN", host_send_cmd(R1_NODE_MAIN, R1_CMD_DC_DUTY, (r1_joint_t)j, v, 0));
    } else {
      reply("RUN", host_send_cmd(node_of(j), j == R1_J_ELBOW ? R1_CMD_ELBOW_RUN : R1_CMD_CART_RUN,
                                 (r1_joint_t)j, v, 0));
    }

  } else if (!strcmp(cmd, "VEL")) {
    const int j = parse_joint(tok[1]);
    if ((j != R1_J_ELBOW && j != R1_J_CART) || !parse_num(tok[2], &v) || v <= 0.0f) {
      pc_printf("ERR VEL uso: VEL CODO <grados/s> | VEL CARRITO <mm/s>");
      return;
    }
    reply("VEL", host_send_cmd(node_of(j), R1_CMD_SPEED, (r1_joint_t)j, v, 0));

  } else if (!strcmp(cmd, "TOOL") || !strcmp(cmd, "HERRAMIENTA") || !strcmp(cmd, "PUMP") ||
             !strcmp(cmd, "BOMBA")) {
    const bool tool = cmd[0] == 'T' || cmd[0] == 'H';
    if (!parse_onoff(tok[1], &v)) {
      pc_printf("ERR %s uso: %s 0|1", cmd, cmd);
      return;
    }
    reply(tool ? "TOOL" : "PUMP",
          host_send_cmd(R1_NODE_AUX, tool ? R1_CMD_TOOL : R1_CMD_PUMP, 0, v, 0));

  } else if (!strcmp(cmd, "LIMIT")) {
    const int j = parse_joint(tok[1]);
    if (j < 0 || !parse_num(tok[2], &v) || !parse_num(tok[3], &v2) || !(v < v2)) {
      pc_printf("ERR LIMIT uso: LIMIT <CARRITO|BASE|HOMBRO|CODO> <min> <max>");
      return;
    }
    const r1_result_t r = host_send_cmd(node_of(j), R1_CMD_LIMIT, (r1_joint_t)j, v, v2);
    if (r == R1_RES_OK) {
      limits[j].min = v;
      limits[j].max = v2;
    }
    reply("LIMIT", r);

  } else if (!strcmp(cmd, "LIMITS")) {
    pc_printf("LIMITS carrito=%.1f..%.1f base=%.1f..%.1f hombro=%.1f..%.1f codo=%.1f..%.1f",
              limits[R1_J_CART].min, limits[R1_J_CART].max, limits[R1_J_BASE].min,
              limits[R1_J_BASE].max, limits[R1_J_SHOULDER].min, limits[R1_J_SHOULDER].max,
              limits[R1_J_ELBOW].min, limits[R1_J_ELBOW].max);

  } else if (!strcmp(cmd, "POS")) {
    const int j = parse_joint(tok[1]);
    const bool rel = tok[2] && !strcmp(tok[2], "REL");
    if ((j != R1_J_BASE && j != R1_J_SHOULDER) || !parse_num(rel ? tok[3] : tok[2], &v)) {
      pc_printf("ERR POS uso: POS <BASE|HOMBRO> <grados> | POS <BASE|HOMBRO> REL <delta>");
      return;
    }
    if (!rel && !in_limits(j, v)) {
      return;
    }
    reply("POS", host_send_cmd(R1_NODE_MAIN, rel ? R1_CMD_DC_REL : R1_CMD_DC_MOVE, (r1_joint_t)j,
                               v, 0));

  } else if (!strcmp(cmd, "PID")) {
    const int j = parse_joint(tok[1]);
    float kd;
    if ((j != R1_J_BASE && j != R1_J_SHOULDER) || !parse_num(tok[2], &v) ||
        !parse_num(tok[3], &v2) || !parse_num(tok[4], &kd)) {
      pc_printf("ERR PID uso: PID <BASE|HOMBRO> <kp> <ki> <kd>");
      return;
    }
    reply("PID", host_send_cmd_ex(R1_NODE_MAIN, R1_CMD_PID, (r1_joint_t)j, 0, v, v2, kd, 0));

  } else if (!strcmp(cmd, "PARAM")) {
    const int j = parse_joint(tok[1]);
    const int p = r1_param_from_name(tok[2]);
    if (j < 0 || p < 0 || !parse_num(tok[3], &v)) {
      pc_printf("ERR PARAM uso: PARAM <junta> <NOMBRE> <valor>");
      return;
    }
    const r1_result_t r = host_send_cmd_ex(node_of(j), R1_CMD_PARAM, (r1_joint_t)j, (uint8_t)p, v,
                                           0, 0, 0);
    if (r == R1_RES_OK || r == R1_RES_CLIPPED) {
      pc_printf("OK PARAM %s %s %g%s", joint_label[j], r1_param_name((r1_param_t)p), v,
                r == R1_RES_CLIPPED ? " recortado" : "");
    } else {
      pc_printf("ERR PARAM %s %s %s", joint_label[j], r1_param_name((r1_param_t)p),
                r1_result_name(r));
    }

  } else if (!strcmp(cmd, "PARAMSAVE")) {
    both("PARAMSAVE", R1_CMD_PARAM_SAVE);

  } else if (!strcmp(cmd, "TEST")) {
    const int j = parse_joint(tok[1]);
    const int t = r1_test_from_name(tok[2]);
    float a[4] = { 0 };
    bool ok = (j == R1_J_BASE || j == R1_J_SHOULDER) && t > 0;
    for (int i = 0; i < 4 && ok && tok[3 + i]; i++) {
      ok = parse_num(tok[3 + i], &a[i]);
    }
    if (!ok) {
      pc_printf("ERR TEST uso: TEST <BASE|HOMBRO> <DIR|RAMP|VELMAP|STEP|CPR|PID_STEP> [a] [b] [c] [d]");
      return;
    }
    reply("TEST", host_send_cmd_ex(R1_NODE_MAIN, R1_CMD_TEST_START, (r1_joint_t)j, (uint8_t)t,
                                   a[0], a[1], a[2], a[3]));

  } else if (!strcmp(cmd, "TESTABORT")) {
    reply("TESTABORT", host_send_cmd(R1_NODE_MAIN, R1_CMD_TEST_ABORT, 0, 0, 0));

  } else if (!strcmp(cmd, "MARK")) {
    reply("MARK", host_send_cmd(R1_NODE_MAIN, R1_CMD_MARK, 0, 0, 0));

  } else if (!strcmp(cmd, "TESTDATA")) {
    float f = -1.0f, t = -1.0f;
    if (tok[1]) parse_num(tok[1], &f);
    if (tok[2]) parse_num(tok[2], &t);
    test_data((int)f, (int)t);

  } else if (!strcmp(cmd, "SEEK")) {
    const int j = parse_joint(tok[1]);
    v2 = 0.0f;
    if ((j != R1_J_ELBOW && j != R1_J_CART) || !parse_num(tok[2], &v) || v == 0.0f ||
        (tok[3] && !parse_num(tok[3], &v2))) {
      pc_printf("ERR SEEK uso: SEEK <CODO|CARRITO> <velocidad con signo> [maximo]");
      return;
    }
    reply("SEEK", host_send_cmd(node_of(j), R1_CMD_SEEK, (r1_joint_t)j, v, v2));

  } else {
    pc_printf("ERR %s desconocido (HELP para la lista)", cmd);
  }
}
