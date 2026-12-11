// pid.h
// Controlador PID generico con saturacion de salida y anti-windup
// (pid_ctrl_t y no pid_t, porque pid_t ya existe en sys/types.h)

#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
  float kp;
  float ki;
  float kd;
  float out_min;
  float out_max;

  // Estado interno
  float integral;           // Termino integral acumulado
  float prev_error;         // Error del paso anterior (para la derivada)
  bool first_run;
} pid_ctrl_t;

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float out_min, float out_max);

// Borra la integral y el estado de la derivada
void pid_reset(pid_ctrl_t *pid);

void pid_set_gains(pid_ctrl_t *pid, float kp, float ki, float kd);

// Discretizado con Euler hacia atras. Tm: periodo de muestreo en segundos.
// Devuelve la salida saturada entre out_min y out_max
float pid_update(pid_ctrl_t *pid, float setpoint, float measurement, float Tm);

#endif
