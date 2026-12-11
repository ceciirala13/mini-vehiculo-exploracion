# Caracterización del motor de rueda del rover

Firmware (ESP32-S3 del rover) + interfaz web local en la PC para caracterizar **un** motor trasero. Los dos
motores son iguales, así que el resultado vale para ambos. Copia de la interfaz de
`RefCode/Test_caracterizacion_control` reducida a estas pruebas, más el control de velocidad de la rueda:

| Prueba | Pestaña | Para qué |
|---|---|---|
| `STEP` | **Lazo abierto** | Escalón de u a lazo abierto → modelo `G_pos = K / (s(τs+1))` y signo del encoder |
| `RAMP` | **Lazo abierto** | Escalera de u (0 → +máx → 0 → −máx → 0) → zona muerta `u0` y `K` en régimen |
| `PID_STEP` | **Posición** | Escalón de referencia con el PID de posición (validación), medido contra simulado |
| `VEL` / `VEL_STEP` | **Velocidad** | Control de velocidad continuo (°/s) y escalón de velocidad a lazo cerrado, medido contra simulado |
| `CPR` | **Encoder** | Giro lento + botón **MARCA** en cada vuelta → cuentas por vuelta de rueda (esperado 1980) |

```
Navegador ──HTTP──▶ PC_INTERFACE/motor_web.py ──USB nativo──▶ ESP32-S3 (main/) ──▶ DRV8873H + encoder
```

No se usa el WiFi del rover: la PC se conecta por el mismo USB con el que se flashea.

## 1. Firmware

```powershell
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash
```

- Motor bajo prueba: `MOTOR_UNDER_TEST` en [main/app_config.h](main/app_config.h) (`1` = M1 / rueda izquierda /
  encoder GPIO44-43, `2` = M2 / rueda derecha / encoder GPIO21-38). El otro puente queda deshabilitado.
- Mismos pines que `Integrado Control WiFi`. Valores por defecto de los parámetros: sección 2 de `app_config.h`
  (`CPR` 1980, `ENC_SIGN` −1 porque el rover cuenta al revés con u > 0).
- Lazo de control a 8 ms en el core 1; hasta 8000 muestras por prueba (CPR muestrea cada 40 ms).
- No hace falta `idf.py monitor`: los logs del firmware llegan a la pestaña **Registro** como líneas `# ...`.

| Archivo | Qué hace |
|---|---|
| `motor_test.c/.h` | Pruebas STEP / RAMP / CPR / PID_STEP / VEL_STEP, PID de posición con perfil, PI de velocidad, prealimentación, cortes de seguridad (versión de un motor de `dc_joints.c`) |
| `cmd.c/.h` | Protocolo de texto con la PC, estado periódico, eventos, watchdog de la PC |
| `pc_link.c/.h` | USB-Serial-JTAG: líneas de la PC y logs |
| `motor_drv.c/.h` | DRV8873H por MCPWM (PWM, freno, rueda libre) |
| `encoder.c/.h` | Encoder en cuadratura x4 en el PCNT |
| `params.c/.h` | Parámetros en marcha (`PARAM`) y guardado en NVS (`PARAMSAVE`) |
| `pid.c/.h` | PID / PI (Euler hacia atrás, anti-windup), usado por los dos lazos |

### Control de velocidad

```
u = KFF_V·vref + DEADBAND·signo(vref) + PI(vref − ω)        (cada 8 ms, recortado a ±U_MAX)
```

- `ω` es la velocidad medida con las cuentas de los últimos `VEL_N` periodos (5 × 8 ms = 40 ms por defecto: con
  1980 cuentas por vuelta una cuenta en 40 ms son ≈ 4,5 °/s, ese es el rizado normal de la medida).
- `vref` sigue al objetivo con aceleración `VACC` [°/s²] (0 = salta).
- `VEL 0` frena con el lazo y, ya quieta, pone el puente en freno (`modo=idle`).

## 2. Interfaz de la PC

```powershell
cd PC_INTERFACE
pip install -r requirements.txt
python motor_web.py                 # abre http://127.0.0.1:8080, elegir el COM del rover y Conectar
python motor_web.py --port SIM      # sin rover: motor simulado
```

| Archivo | Qué es |
|---|---|
| `motor_web.py` | Servidor HTTP + eventos (SSE). Al conectar manda `WATCHDOG 1000` y los parámetros guardados |
| `motor_serial.py` | Protocolo de texto con el ESP32 |
| `motor_ident.py` | Análisis de las pruebas y diseño del PID / PI (`python motor_ident.py runs/x.csv`, `--design`, `--design-vel` también funcionan solos) |
| `motor_sim.py` | Motor simulado (`SIM`) con la misma lógica que el firmware |
| `web/` | Página (`index.html`, `app.js`, `plot.js`) |
| `motor_params.json` | Parámetros y modelo (se crea al guardar) |
| `runs/*.csv` | Cada prueba descargada |

Seguridad: **PARAR** (o **Esc** / **Espacio**) manda `STOP`; si el navegador deja de responder 1,5 s, la PC manda
`STOP`; si la PC deja de mandar líneas 1 s, el ESP32 frena solo. Cada prueba exige tildar "rueda libre y zona
despejada". El firmware corta por recorrido máximo y por bloqueo (|u| ≥ `STALL_U` sin cuentas durante 1 s).
En `RAMP` el bloqueo solo cuenta mientras u sube y después de que la rueda arrancó en ese sentido (debajo de la
zona muerta la rueda está quieta a propósito). La escalera se recorta a `TEST_UCAP` y a los 64 s del buffer; la
página muestra lo que va a correr de verdad.

## 3. Secuencia sugerida

Rover **sobre un soporte, ruedas en el aire**, batería conectada.

1. **Encoder → ZERO** y girar la rueda una vuelta a mano: las cuentas deben subir ≈ 1980 hacia adelante.
2. **Lazo abierto → STEP** con u = 30 %, 1000 ms. Si el ángulo va al revés que u, el análisis sugiere `ENC_SIGN`:
   **Aplicar sugeridos** y repetir. Si la rueda gira hacia atrás con u > 0, cambiar `MOTOR_SIGN` y `ENC_SIGN`
   juntos (Parámetros).
3. **Lazo abierto → RAMP** (u máx 30 %, 100 ms por 1 %). Da el u de arranque / parada en cada sentido y la zona
   muerta `u0` (corte de la recta velocidad-vs-u de la escalera). **Aplicar sugeridos** carga `u0` en el modelo y
   `DEADBAND = 0,8·u0`. Hacerlo **antes** de los STEP: con `u0` cargado el STEP calcula `K` sin la zona muerta.
4. Repetir `STEP` con otro u (por ejemplo 50 %) y en el otro sentido. **Aplicar sugeridos** guarda `K` y `τ` en el
   modelo y `KFF_V = 1/K`, `KFF_A = τ/K`. (Sin RAMP, la zona muerta sale de dos STEP de distinto |u|:
   `u0 = (u1·Kw2 − u2·Kw1) / (Kw2 − Kw1)`, y se carga a mano en la tarjeta **Modelo de la rueda**.)
5. **Encoder**: `CPR` a 20 %, apretar **MARCA** (o **M**) cada vez que la marca de la rueda pasa por la referencia,
   5–10 vueltas. **Aplicar sugeridos** ajusta `CPR` si difiere de 1980.
6. **Velocidad → Diseño del PI** (escalón en °/s que se va a usar; simula la planta identificada con el lazo del
   firmware) → **Usar estas ganancias**. Diseñar con un escalón que no lleve u a `U_MAX`.
7. **Velocidad → VEL_STEP** (por ejemplo ±200 °/s, con escalón y con rampa `VACC`): medido contra simulado.
   Después probar el control continuo: objetivo, tildar "rueda libre", **Girar**; **Frenar** para parar.
8. **Posición → Diseñar → Usar estas ganancias → PID_STEP** (90°, con y sin perfil), si hace falta el lazo de posición.
9. **Parámetros → Guardar en el ESP32 (NVS)** cuando esté todo bien.

## 4. Protocolo (USB, una orden por línea)

| Orden | Qué hace |
|---|---|
| `TEST STEP [u%] [ms] [recorrido°] [0 freno / 1 libre]` | Escalón a lazo abierto (0,5 s quieto antes, 1 s después). Por defecto `TEST_UCAP/2`, 1000, 3600, 0 |
| `TEST RAMP [u_máx%] [ms por 1 %] [recorrido°]` | Escalera 0 → +u_máx → 0, freno 300 ms, 0 → −u_máx → 0. Por defecto `TEST_UCAP`, 100, 360000 |
| `TEST CPR [u%] [s] [recorrido°] [marcas]` | Giro constante (con `SLEW`). Por defecto 20, 60, 36000, 0 (= hasta el tiempo) |
| `TEST PID_STEP <escalón°> [ms] [1 perfil / 0 escalón]` | Escalón de referencia con el PID. Al terminar queda sosteniendo (`modo=pos`) |
| `TEST VEL_STEP <°/s> [ms] [1 rampa VACC / 0 escalón]` | 0,5 s quieto, la velocidad durante `ms` (por defecto 2000) y 1 s de vuelta a 0, con el PI. \|v\| ≤ 5000 |
| `VEL <°/s>` | Control de velocidad continuo (`modo=vel`) hasta `VEL 0`, `STOP` o el watchdog |
| `TESTABORT` · `MARK` · `TESTDATA [parte] [parte]` | Cortar · marcar la muestra actual · descargar (`TD` … `TDEND`) |
| `PARAM <NOMBRE> <valor>` · `PARAMS` · `PARAMSAVE` | Cambiar / listar (`PRM …`) / guardar en NVS |
| `STOP` · `ZERO` · `STATUS` · `STREAM <hz>` · `WATCHDOG <ms>` · `PING` · `HELP` | |

Respuestas: `OK <orden>` (`recortado` si se ajustó a un tope), `ERR <orden> <motivo>`, eventos `EV MCU test_done |
test_aborted | done | fault | pc_timeout` y estado
`ST cnt= deg= vel= u= ref= obj= vref= vobj= modo=idle|test|pos|vel test=idle|running|done|aborted test_tipo=
test_id= test_n= test_marcas= test_motivo=none|stop|user|travel|stall|full|marks|pc test_dt=` (`vref`/`vobj`:
referencia y objetivo de velocidad en °/s).
Muestras `TD <primera> <n> u_x100,cuentas,flags,ref_x100 …`, 8 por línea (flags: 1 = MARK, 4 = escalón de referencia
aplicado; `ref` = referencia de posición en ° en PID_STEP, de velocidad en °/s en VEL_STEP, 0 en el resto).

Parámetros (`PARAM`): `CPR GEAR ENC_SIGN MOTOR_SIGN KP KI KD U_MAX DEADBAND TOL VMAX ACCEL TEST_UCAP SLEW SETTLE_MS
STALL_U KFF_V KFF_A VKP VKI VACC VEL_N` (ángulos en grados de rueda, u en %; `VKP` en % por °/s, `VKI` en % por °,
`VACC` en °/s², `VEL_N` en periodos de 8 ms, 1–25).
