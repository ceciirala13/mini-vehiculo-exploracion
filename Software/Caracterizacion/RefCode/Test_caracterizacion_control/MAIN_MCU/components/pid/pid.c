#include "pid.h"

static float clamp(float value, float min, float max) {
  if (value > max) {
    return max;
  }
  if (value < min) {
    return min;
  }
  return value;
}

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float out_min, float out_max) {
  pid->out_min = out_min;
  pid->out_max = out_max;
  pid_set_gains(pid, kp, ki, kd);
  pid_reset(pid);
}

void pid_reset(pid_ctrl_t *pid) {
  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->first_run = true;
}

void pid_set_gains(pid_ctrl_t *pid, float kp, float ki, float kd) {
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
}

// Euler hacia atras (s = (z - 1) / (Tm z)):
//   uP[k] = Kp * e[k]
//   uI[k] = uI[k-1] + Ki * Tm * e[k]
//   uD[k] = (Kd / Tm) * (e[k] - e[k-1])
float pid_update(pid_ctrl_t *pid, float setpoint, float measurement, float Tm) {
  float e = setpoint - measurement;

  float uP = pid->kp * e;

  // Derivada sobre el error: uD = 0 en el primer paso para evitar pico inicial
  float uD = 0.0f;
  if (!pid->first_run && Tm > 0.0f) {
    uD = (pid->kd / Tm) * (e - pid->prev_error);
  }
  pid->prev_error = e;
  pid->first_run = false;

  // Anti-windup: no se integra si la salida satura y el error empuja hacia el mismo lado
  float uI = clamp(pid->integral + pid->ki * Tm * e, pid->out_min, pid->out_max);
  float u = uP + uI + uD;
  bool windup = (u > pid->out_max && e > 0.0f) || (u < pid->out_min && e < 0.0f);
  if (!windup) {
    pid->integral = uI;
  }

  return clamp(uP + pid->integral + uD, pid->out_min, pid->out_max);
}
