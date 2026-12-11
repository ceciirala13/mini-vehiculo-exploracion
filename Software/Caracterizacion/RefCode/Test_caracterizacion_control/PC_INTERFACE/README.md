# Interfaz web de la PC — R1 (caracterización y control)

Página web **local**: corre en la misma PC, no hay que conectarse a ningún WiFi. El navegador habla con
`r1_web.py`, que habla por USB con el HOST, y el HOST sigue usando ESP-NOW con MAIN y AUX.

```
Navegador ──HTTP──▶ r1_web.py (PC) ──USB──▶ HOST ──ESP-NOW──▶ MAIN / AUX
```

## Instalar y abrir

```
pip install -r requirements.txt
python r1_web.py                 # abre http://127.0.0.1:8080
python r1_web.py --port SIM      # sin placas: HOST simulado con modelo de los motores
python r1_web.py --port /dev/ttyACM0
```

Opciones: `--http <puerto>`, `--no-browser`, `--lan` (escucha en la red local, **sin autenticación**).

| Archivo | Qué es |
|---|---|
| `r1_web.py` | Servidor HTTP + eventos (SSE). Solo biblioteca estándar |
| `r1_serial.py` | Protocolo de texto del HOST (`../HOST_MCU/COMANDOS.md`) |
| `r1_sim.py` | HOST simulado (`SIM`): misma lógica que el firmware v4 + modelo de los motores |
| `r1_ident.py` | Análisis de las pruebas y diseño del PID (reemplaza MATLAB / Simulink) |
| `web/` | Página (`index.html`, `app.js`, `plot.js`, `three.min.js` local) |
| `motor_params.json` | Parámetros que la PC manda al robot (se crea al guardar). También es la entrada de `../../Test_integrado_control_LC/tools/gen_motor_params.py`, que los fija en el firmware de lazo cerrado |
| `r1_grav.py` | Ajuste de la gravedad del hombro a partir de varias `RAMP` (`GRAV`, `GRAV_OFS`) |
| `analisis/` | Gráficos de la identificación, el diseño del PID y la gravedad del hombro |
| `runs/*.csv` | Cada prueba descargada |

## Seguridad

- **PARAR TODO** (o **Esc** / **Espacio**) manda `STOP`.
- Al conectar, el servidor manda `WATCHDOG 1000`: si el servidor se cierra o se cuelga, el HOST manda STOP.
- El navegador avisa que sigue vivo cada 300 ms. Si se cierra la pestaña o se cuelga más de 1,5 s, el
  servidor manda STOP y deja de mantener vivo el watchdog del HOST.
- Las pruebas exigen tildar "eje libre y zona despejada" cada vez.

## Pestañas

- **Control**: lazo abierto (PWM de base y hombro, codo y carrito por posición o giro continuo),
  herramienta, bomba, finales de carrera y **Fijar cero**.
- **Pruebas**: elegir junta y prueba (`DIR`, `RAMP`, `VELMAP`, `STEP`, `CPR`, `PID_STEP`), sus argumentos,
  confirmar y **Iniciar**. Al terminar descarga los datos, los guarda en `runs/` y muestra el análisis y el
  gráfico. **Aplicar sugeridos** guarda los valores en `motor_params.json` y los manda al robot.
  En `CPR` apretar **MARCA** (o la tecla **M**) cada vez que pasa la marca del eje.
  Abajo, **SEEK** para los steppers (buscar el FC y contar pasos).
- **Posición**: PID de base y hombro (objetivo absoluto o ±1/±10°), ganancias, **Diseñar** (a partir del
  modelo identificado) y validación con `PID_STEP` (medido contra simulado en el gráfico).
- **Parámetros**: todos los parámetros de cada junta, guardar, enviar y guardar en la NVS del robot.
- **Registro**: todo lo que va y viene, y un campo para mandar comandos a mano (`HELP`).

## Secuencia de caracterización sugerida (por cada motor DC)

Banco: eje libre, fuente con límite de corriente bajo, `TEST_UCAP` 30–40 % la primera vez.

1. `DIR` con u bajo: confirma que el encoder cuenta y su signo (sugiere `ENC_SIGN`). Si el giro físico con
   u > 0 es el contrario al deseado, cambiar `MOTOR_SIGN` y `ENC_SIGN` juntos.
2. `CPR` (banco, con una marca en el eje): unas 5–10 marcas. Confirma las cuentas por vuelta (base:
   35640 esperado; hombro: depende de la reducción que se compró).
3. `RAMP`: zona muerta en ambos sentidos → `DEADBAND` y `modelo.u0`.
4. `VELMAP`: velocidad de régimen vs u → `K` y linealidad.
5. `STEP` en 2–3 amplitudes y ambos sentidos → `K` y `τ` (`G_pos = K / (s(τs+1))`).
6. **Posición → Diseñar** → **Usar estas ganancias** (también manda `KFF_V = 1/K` y `KFF_A = τ/K`, la
   prealimentación del perfil) → `PID_STEP` con perfil para validar.
7. Hombro, con el brazo armado: **Fijar cero** con el hombro horizontal y el codo estirado, y `RAMP` (recorrido
   máx. 10°, `40 100 10`) en varios ángulos entre −10° y 95°. La asimetría entre sentidos es la gravedad.
   Con el cero en la horizontal y el codo estirado, `python r1_grav.py --plot --write` junta todas las
   `runs/*_hombro_RAMP.csv`, ajusta `GRAV·cos(q + GRAV_OFS)` y lo guarda en `motor_params.json` (el ángulo de
   cada prueba lo guarda la interfaz como `deg0`; si falta, darlo a mano: `archivo.csv@45`). Sin `--write`
   solo muestra el resultado.
8. **Guardar en el robot (NVS)** cuando esté todo bien.
