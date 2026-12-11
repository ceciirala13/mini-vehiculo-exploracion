# R1 — Caracterización de motores y control de posición

Proyecto de pruebas para **caracterizar los motores DC** de base y hombro, **diseñar su PID** y medir la
**gravedad del hombro**, manejado desde una **página web local**. Las pruebas las ejecuta el MCU, con topes de
seguridad.

Los valores que salen de acá (`PC_INTERFACE/motor_params.json`) los usa `../Test_integrado_control_LC`:
su `tools/gen_motor_params.py` los compila en el firmware (`r1_motor_params.h`). Después de cambiar algo acá,
correr ese script y reflashear MAIN y AUX allá.

```
Navegador ──HTTP──▶ r1_web.py (PC) ──USB──▶ HOST (ESP32-S3 #2) ──ESP-NOW──▶ MAIN (ESP32-S3 #1): base, hombro, codo
 (localhost)                                                    └─ESP-NOW──▶ AUX  (ESP32)      : carrito, herramienta, bomba
```

## Qué placas flashear

Para las pruebas de base y hombro alcanza con flashear **MAIN y HOST** desde este proyecto. El **AUX no**: el de
este proyecto tiene el pinout viejo (carrito 21/23, FC2 22, FC ventosa 15, bomba 27/14, herramienta 18/19) y el
robot está cableado como `Test_integrado_control_LC`. Los dos usan el protocolo v4, así que el AUX de LC sirve.
Al terminar, volver a flashear MAIN y HOST desde `Test_integrado_control_LC`.

En este firmware el FC del hombro está en el GPIO 9 del MAIN, que ya no está cableado: durante las pruebas del
hombro el FC no corta.

## Qué tiene

| Parte | Qué hace |
|---|---|
| MAIN: tarea de control | Core 1, cada 8 ms. Cada junta DC en un modo: frenada, lazo abierto (con límite de variación `SLEW`), prueba o PID |
| MAIN: pruebas | `DIR`, `RAMP`, `VELMAP`, `STEP`, `CPR`, `PID_STEP`. Muestras en RAM (hasta 4000) que la PC descarga por partes |
| MAIN: PID de posición | Perfil de referencia (`VMAX`, `ACCEL`), prealimentación del perfil (`KFF_V`, `KFF_A`), zona muerta, gravedad, saturación, criterio de llegada y corte por bloqueo o FC |
| Parámetros en marcha | CPR, signos, ganancias, topes… se cambian sin reflashear (`PARAM`) y se guardan en NVS (`PARAMSAVE`) |
| Codo y carrito | `SEEK`: gira hasta el final de carrera y guarda los pasos |
| PC | Servidor web, análisis de las pruebas, diseño del PID en Python, ajuste de la gravedad (`r1_grav.py`), HOST simulado |

## Estructura

```
common/components/
  r1_protocol/   protocolo v4: órdenes, parámetros, pruebas, estado, partes de datos
  r1_link/       ESP-NOW
  drv8825/       stepper
MAIN_MCU/main/   main_config.h, dc_joints.c (control, pruebas, PID), params.c (+ NVS), elbow.c, link_main.c
MAIN_MCU/components/  drv8874, encoder, pid
AUX_MCU/main/    cart.c, link_aux.c (pinout viejo, ver arriba)
HOST_MCU/        host_cmd.c, host_link.c, COMANDOS.md
PC_INTERFACE/    r1_web.py, web/, r1_ident.py, r1_grav.py, r1_sim.py, r1_serial.py, README.md
```

## Compilar y flashear

```
cd MAIN_MCU && idf.py build flash monitor     # por el puerto UART (GPIO 20 es el USB D+)
cd HOST_MCU && idf.py build flash             # después la PC usa el puerto USB nativo
```

En Windows, desde la terminal *ESP-IDF 6.0 PowerShell*.

## Abrir la interfaz

```
cd PC_INTERFACE
pip install -r requirements.txt               # pyserial, numpy, scipy
python r1_web.py                              # abre http://127.0.0.1:8080
python r1_web.py --port SIM                   # sin placas
```

Uso de cada pestaña y secuencia de caracterización en [`PC_INTERFACE/README.md`](PC_INTERFACE/README.md);
comandos de texto en `HOST_MCU/COMANDOS.md`.

## Pruebas de los motores DC

| Prueba | Qué hace el motor | Qué se obtiene |
|---|---|---|
| `DIR` | Pulso +u y −u | El encoder cuenta y su signo → `ENC_SIGN` |
| `CPR` | Giro lento; el usuario aprieta **MARCA** cada vez que pasa la marca del eje | Cuentas por vuelta → `CPR` |
| `RAMP` | Escalera de u de a 1 % en sentido + y después en − | Zona muerta → `DEADBAND`; en el hombro, la asimetría entre sentidos es la gravedad |
| `VELMAP` | Niveles de u, ida y vuelta | Velocidad de régimen vs u → ganancia `K` y linealidad |
| `STEP` | Escalón de u (sin `SLEW`) | `K` y `τ` de `G_pos = K / (s(τs+1))` |
| `PID_STEP` | Escalón de referencia a lazo cerrado | Sobrepico, tiempos y error, comparado con la simulación |

En `RAMP`, si el sentido + llega al recorrido máximo, la prueba pasa al sentido − en lugar de terminar (con el
brazo armado el hombro sube enseguida), y en − puede bajar hasta el recorrido por debajo del ángulo inicial.

## Resultados (en `PC_INTERFACE/motor_params.json`)

| | Base | Hombro |
|---|---|---|
| Motor | JGB37-520 12 V, encoder 11 PPR, reductora 1:810 | PGM36-555 12 V, encoder 16 PPR, reductora 1:721 |
| CPR medido | 35490 | 46091.5 |
| Modelo `K / (s(τs+1))` | K 0.72618, τ 0.05451 s, u0 1.0 | K 0.6164, τ 0.06527 s, u0 3.25 |
| Kp / Ki / Kd | 39.8492 / 0 / 0.54304 | 31.1432 / 0 / 0.50818 |
| `KFF_V` / `KFF_A` | 1.3771 / 0.07506 | 1.6223 / 0.10589 |
| `DEADBAND` | 0.8 % | 2.6 % |
| `ENC_SIGN` / `MOTOR_SIGN` | −1 / 1 | 1 / −1 (brazo montado en su lado definitivo) |
| `GRAV` / `GRAV_OFS` | — | 11.17 % / −4° |

La gravedad del hombro sale de `RAMP` en 8 ángulos (−8° a 95°, codo estirado, cero en la horizontal) ajustados
con `r1_grav.py` (gráfico en `PC_INTERFACE/analisis/gravedad_hombro.png`). Cerca de la horizontal el brazo baja
apenas el PWM deja de sostenerlo, así que ahí la medición es un mínimo: si en LC el hombro queda un poco bajo
cerca de 0°, subir `GRAV` a 12–13.

Los signos del hombro se invirtieron porque el brazo se montó del otro lado del eje: si se vuelve a probar con
el brazo del lado contrario, el sentido + queda al revés.

## Seguridad

- Toda prueba: `|u| ≤ TEST_UCAP` (40 % por defecto), recorrido máximo, corte por FC de la junta, límite por
  software (con cero), bloqueo (`|u| ≥ STALL_U` sin cuentas durante 1 s), `STOP`, `TESTABORT` y pérdida de
  enlace. Durante una prueba la otra junta DC queda frenada y el codo no se puede mover.
- La página exige confirmar "eje libre y zona despejada" antes de cada prueba.
- **PARAR TODO** / **Esc** / **Espacio** → `STOP`.
- Si se cierra la página, el servidor manda `STOP`; si se cierra el servidor, el watchdog del HOST manda `STOP`.
- Primera vez con cada motor: banco, eje libre, fuente con límite de corriente bajo, `TEST_UCAP` 30–40 %.
