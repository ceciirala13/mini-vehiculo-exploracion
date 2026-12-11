# Reporte: caracterización del motor de rueda y control de velocidad

Rover de exploración, motor trasero (M1, rueda izquierda), 7 de diciembre de 2026.
Banco: rover sobre un soporte con **la rueda en el aire**, batería 3S, DRV8873H con PWM a 20 kHz
(una entrada con PWM y la otra en 0). Firmware y herramientas en esta carpeta; datos crudos en
`PC_INTERFACE/runs/`. Los dos motores traseros son iguales, así que los resultados se usan para los dos.

## Resumen

| Qué | Resultado |
|---|---|
| Cuentas por vuelta de rueda | **1496** (medido 1485 ± 18) → caja **1:34**, no 1:45 |
| Zona muerta | arranca con u ≈ **51 %**, se detiene por debajo de ≈ **41 %** |
| Curva en régimen (150–700 °/s) | **u ≈ 44,7 % + 0,0473 %/(°/s) · ω** |
| Constante de tiempo | τ ≈ 55–61 ms |
| Velocidad medida | 700 °/s (117 rpm) con u = 78 % |
| Control de velocidad elegido | DEADBAND 42 %, KFF_V 0,0473, VKP 0,03, VKI 0,2 (a 8 ms) |
| Resultado en banco | sobrepico 3–11 %, establecimiento 0,03–0,23 s de 300 a 700 °/s |
| Pasado al firmware integrado | DEADBAND 42 %, KFF_V 0,0473, **KP 0,02, KI 0,1** (a 20 ms, ventana 40 ms) |

## 1. Encoder: cuentas por vuelta (prueba CPR)

Tres pruebas a u = 50–55 %, marcando a mano cada vuelta de la rueda (28 vueltas en total).

![CPR](reporte/cpr.png)

- Media 1485,5 cuentas, desvío 94 por vuelta (es la imprecisión de marcar a mano), error de la media ± 18.
- 11 PPR × 4 flancos × **34** = **1496** cae dentro del error; 11 × 4 × 45 = 1980 queda a ~27 veces ese error.
  La caja es 1:34. Todas las velocidades que se medían con 1980 estaban subestimadas en un 24 %
  (× 34/45).

## 2. Lazo abierto

### RAMP (zona muerta)

Escalera de u de 1 % cada 100 ms hasta ±60 %.

![RAMP](reporte/ramp.png)

| | Sentido + | Sentido − |
|---|---|---|
| u de arranque (subiendo) | 52 % | 50 % |
| u de parada (bajando) | 41 % | 40 % |

La rueda necesita ~10 puntos más para arrancar que para seguir girando (fricción estática). Los dos
sentidos son prácticamente iguales.

### STEP (dinámica)

Escalones de u = 60 % (con CPR ya corregido). Ajuste `G = K / (τs + 1)` sobre la zona muerta u0 = 39,7 %:

![STEP](reporte/step.png)

| Prueba | Velocidad final | K [°/s por %] | τ |
|---|---|---|---|
| 60 %, 1000 ms, freno | 302 °/s | 14,9 | 55 ms |
| 60 %, 1500 ms, libre | 312 °/s | 15,4 | 61 ms |

El ajuste es casi perfecto (R² = 1,000), pero **el motor no es lineal**: un solo K no sirve para todo el rango.

### Curva estática

Juntando la bajada de la RAMP (cambia lento, queda cerca del equilibrio) y los finales de los escalones de
velocidad:

![Curva estática](reporte/mapa_estatico.png)

- Entre 42 % y 60 % la rueda gana ~15 °/s por cada %, y entre 60 % y 80 % ~21 °/s por cada %.
- Entre 150 y 700 °/s los puntos caen en una recta: **u = 44,7 + 0,0473·ω**. Esa recta es la
  prealimentación del control.
- Entre sesiones (tarde/noche) la u necesaria cambió ~2 puntos (batería, temperatura); eso lo corrige el
  integrador.

## 3. Control de velocidad

Ley de control (firmware de caracterización, `main/motor_test.c`, cada 8 ms):

```
u = DEADBAND·signo(vref) + KFF_V·vref + VKP·(vref − ω) + VKI·∫(vref − ω) dt
```

con ω medida con las cuentas de los últimos 40 ms. Con 1496 cuentas por vuelta, una cuenta en 40 ms son
6 °/s: ese es el rizado normal de la medida.

### Cómo se eligieron las ganancias

1. El botón **Diseñar** de la interfaz usa un modelo lineal (K, τ, u0) y propuso VKP 0,103 / VKI 0,85.
   Con el motor real eso daba ~25 % de sobrepico: el modelo lineal no sirve con esta zona muerta.
2. Se armó un modelo con la curva estática medida, la fricción estática (arranca 51 %, para 41 %), τ y el
   encoder cuantizado. Reproduce las mediciones con un error medio del 4 % (subestima algo los picos a alta
   velocidad).
3. Con ese modelo se buscó la combinación que mejor aguanta τ entre 40 y 65 ms y la variación de la planta
   entre sesiones. La clave es la prealimentación: con la recta medida, el primer u del escalón ya es casi el
   de régimen y el PI solo corrige.

### Resultados en banco

![VEL_STEP antes y después](reporte/vel_step.png)

| Escalón | Antes (KFF_V 0,0651, DB 31,8, VKP 0,04, VKI 0,41) | **Final (KFF_V 0,0473, DB 42, VKP 0,03, VKI 0,2)** |
|---|---|---|
| 150 °/s | 4,2 % · 0,35 s | 4,2 % · 0,87 s * |
| 300 °/s | 3,2 % · 0,36 s | 3,2 % · 0,23 s |
| 500 °/s | 22 % · 0,47 s | **4,6 % · 0,03 s** |
| 700 °/s | 18,5 % · 0,17 s | **10,8 % · 0,14 s** |

Sobrepico · tiempo de establecimiento (banda ±5 %). Error final < 1 °/s en todos.

\* A 150 °/s la banda del 5 % (±7,5 °/s) es casi igual a la resolución de la medida (±6 °/s): la rueda llega
en ~0,1 s y queda en 150 ± 6; el "0,87 s" es una cuenta de más que sale de la banda. Lo mismo vale para los
3–4 % de sobrepico a 150 y 300 °/s.

Limitaciones:
- Por debajo de ~100 °/s (~17 rpm) la fricción estática hace que la rueda arranque a saltos.
- Todo se midió con la rueda en el aire. En el suelo hay más carga: puede hacer falta subir algo DEADBAND.
- Sin prealimentación de velocidad (solo DEADBAND 42 y PI 0,05 / 0,8) la simulación daba aún menos sobrepico
  (< 4 %) a cambio de ser algo más lento; no se probó en banco.

## 4. Paso al firmware integrado (`Software/Integrado Control WiFi`)

El lazo del firmware integrado corre cada **20 ms** (no 8) y medía la velocidad en **100 ms**. Simulando
ese lazo con el modelo identificado:

| Configuración (20 ms) | Peor sobrepico simulado |
|---|---|
| Ventana 100 ms, KP 0,03 / KI 0,2 | 30 % |
| Ventana 40 ms, KP 0,03 / KI 0,2 | 14 % |
| **Ventana 40 ms, KP 0,02 / KI 0,1** | **3,6 %** |

Cambios en `main/app_config.h` y `main/motion_control.c`:

| Parámetro | Antes | Ahora |
|---|---|---|
| `ENC_GEAR_RATIO` | 45 (1980 cuentas) | **34 (1496 cuentas)** |
| `ENC_SPEED_WINDOW_SAMPLES` | 5 (100 ms) | **2 (40 ms)** |
| `WHEEL_MAX_RPM` | 90 (medido con 1980) | **119** (la misma velocidad real: 90 × 45/34) |
| Prealimentación | el comando, remapeado a 12–100 % | **`SPEED_CTRL_DEADBAND_PCT` 42 + `SPEED_CTRL_KFF_V` 0,0473·v** |
| `SPEED_CTRL_KP` | 0,5 % por % de velocidad | **0,02 % por °/s** |
| `SPEED_CTRL_KI` | 2,0 | **0,1 % por °** |
| `MOTOR_MIN_DUTY_PCT` (solo lazo abierto) | 12 | **42** |

El firmware integrado compila. **Falta probarlo en el rover**: en el suelo, medir las rpm al 100 % para
confirmar `WHEEL_MAX_RPM` y ver si con la carga hace falta subir `SPEED_CTRL_DEADBAND_PCT`.

## Datos

| Archivo (`PC_INTERFACE/runs/`) | Prueba |
|---|---|
| `20261207_181818/181954/182138_motor_CPR.csv` | CPR |
| `20261207_182455_motor_RAMP.csv` | RAMP |
| `20261207_182636/183004_motor_STEP.csv` | STEP 60 % (el de las 18:10 se hizo con CPR 1980 y no se usa) |
| `20261207_1854xx–1855xx_motor_VEL_STEP.csv` | VEL_STEP con VKP ≈ 0,062 (primeras pruebas) |
| `20261207_1921xx–1922xx`, `1929xx–1930xx` | VEL_STEP con los valores "antes" |
| `20261207_1934xx–1935xx_motor_VEL_STEP.csv` | VEL_STEP con los valores finales |
