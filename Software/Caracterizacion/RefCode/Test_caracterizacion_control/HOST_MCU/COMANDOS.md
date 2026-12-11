# HOST — comandos desde la PC

Etapa actual: **lazo abierto**, sin PID, sin WiFi propio en ninguna placa y **finales de carrera solo de lectura** (no detienen ningún motor).

## Conexión

| Placa | Puerto | Para qué |
|---|---|---|
| HOST | **USB** (nativo) | Comandos de la PC. Cualquier terminal serie (PuTTY, monitor serie de VS Code, Arduino IDE…), fin de línea `\n` o `\r\n`. La velocidad en baudios no importa |
| HOST | UART | Solo logs de ESP-IDF (`idf.py monitor`) |
| MAIN | UART | Flasheo y logs (no usar el USB nativo: el GPIO 20 maneja la base) |
| AUX | USB de la placa | Flasheo y logs |

Al arrancar, el HOST escribe `# R1 HOST listo`. Mayúsculas o minúsculas da igual.

## Órdenes

| Orden | Qué hace | Nodo |
|---|---|---|
| `ZERO` | Fija el cero de **todo el conjunto** en la posición actual (encoders, codo y carrito). Hace falta antes de mover el codo o el carrito a posiciones absolutas | MAIN + AUX |
| `STOP` | Frena base y hombro, detiene codo y carrito, apaga la herramienta. **La bomba no cambia** | MAIN + AUX |
| `RUN <junta> <vel>` | **Encender / apagar** un motor (lo que usa la interfaz). El signo da el sentido; `0` apaga. `BASE`/`HOMBRO`: % de PWM (−100..100); `CODO`: °/s; `CARRITO`: mm/s. Gira hasta que se apague; con `ZERO` hecho se detiene solo en el límite (`EV MAIN limit_elbow`, `EV AUX soft_limit`, `EV MAIN limit_base`…). Con el motor encendido, otro `RUN` cambia velocidad o sentido sin detenerlo | según junta |
| `BASE <pwm%>` | Lazo abierto, −100 a 100. `BASE 0` frena (igual que `RUN BASE`) | MAIN |
| `HOMBRO <pwm%>` | Igual que la base | MAIN |
| `CODO <grados>` | Posición absoluta (requiere `ZERO`) | MAIN |
| `CODO REL <grados>` | Movimiento relativo (no requiere `ZERO`) | MAIN |
| `CARRITO <mm>` | Posición absoluta (requiere `ZERO`). Alias `CARRO` | AUX |
| `CARRITO REL <mm>` | Movimiento relativo | AUX |
| `VEL CODO <grados/s>` · `VEL CARRITO <mm/s>` | Velocidad de los steppers | MAIN / AUX |
| `TOOL 0\|1` (`HERRAMIENTA`) | Herramienta a % fijo (`TOOL_PCT_DEFAULT`) | AUX |
| `PUMP 0\|1` (`BOMBA`) | Bomba de vacío | AUX |
| `LIMIT <junta> <min> <max>` | Cambia los límites (junta: `CARRITO`, `BASE`, `HOMBRO`, `CODO`) | según junta |
| `LIMITS` | Muestra los límites vigentes | HOST |
| `STATUS` | Una línea de estado | HOST |
| `STREAM <hz>` | Estado periódico (0 = apagado, máx. 20). Para la interfaz gráfica: `STREAM 10` | HOST |
| `WATCHDOG <ms>` | Si la PC no manda ninguna línea en ese tiempo, el HOST manda STOP a MAIN y AUX (una vez) y avisa `EV HOST pc_timeout`. `0` = apagado (valor al arrancar); 200 a 60000 ms | HOST |
| `PING` | No hace nada ni responde; solo mantiene vivo el watchdog | HOST |
| `HELP` | Lista de órdenes | HOST |

### Caracterización y control (protocolo v4)

| Orden | Qué hace | Nodo |
|---|---|---|
| `POS <BASE\|HOMBRO> <grados>` | PID a una posición absoluta (requiere `ZERO`), con perfil `VMAX`/`ACCEL`. Al llegar: `EV MAIN done_base` / `done_shoulder` y sigue sosteniendo | MAIN |
| `POS <BASE\|HOMBRO> REL <grados>` | PID relativo (al objetivo vigente si ya estaba en PID) | MAIN |
| `PID <BASE\|HOMBRO> <kp> <ki> <kd>` | Ganancias (u en % de PWM, error en grados) | MAIN |
| `PARAM <junta> <NOMBRE> <valor>` | Parámetro en marcha: `CPR GEAR ENC_SIGN MOTOR_SIGN KP KI KD U_MAX DEADBAND TOL VMAX ACCEL GRAV GRAV_OFS TEST_UCAP SLEW HOLD_LINK SETTLE_MS STALL_U FC_STOP KFF_V KFF_A` (base/hombro), `GEAR` (codo), `MM_PER_REV` (carrito) | según junta |
| `PARAMSAVE` | Guarda los parámetros en la NVS de MAIN y AUX (se cargan al arrancar) | MAIN + AUX |
| `TEST <BASE\|HOMBRO> <tipo> [a] [b] [c] [d]` | Prueba ejecutada por el MAIN (ver tabla de abajo). `0` o vacío = valor por defecto | MAIN |
| `TESTABORT` | Corta la prueba (freno) | MAIN |
| `MARK` | Marca la muestra actual (prueba `CPR`: cada vez que pasa la marca del eje) | MAIN |
| `TESTDATA [desde] [hasta]` | Descarga las muestras de la última prueba (partes de 32). Responde líneas `TD` y al final `TDEND` | MAIN |
| `SEEK <CODO\|CARRITO> <vel±> [máximo]` | Gira hasta que se presiona el FC de ese sentido (o hasta el máximo): `EV … seek_done` / `seek_fail`; los pasos quedan en `seek_codo` / `seek_carrito` de `SX` | MAIN / AUX |

Pruebas (`TEST`). Todas: `|u| ≤ TEST_UCAP`, se cortan por recorrido máximo, FC de la junta (si `FC_STOP = 1`, salvo `CPR`), límite por software (con `ZERO`), bloqueo (`|u| ≥ STALL_U` sin cuentas durante 1 s), `STOP`, `TESTABORT`, watchdog de la PC o pérdida de enlace. La otra junta DC queda frenada y el codo no se puede mover.

| Tipo | a | b | c | d |
|---|---|---|---|---|
| `DIR` | u [%] (15) | pulso [ms] (300) | recorrido máx [°] (90) | — |
| `RAMP` | u máx [%] (TEST_UCAP) | ms por cada 1 % (100) | recorrido máx [°] (180) | — |
| `VELMAP` | u máx [%] (TEST_UCAP) | paso [%] (10) | recorrido máx [°] (360) | ms por nivel (1000) |
| `STEP` | u con signo [%] (TEST_UCAP/2) | duración [ms] (1000) | recorrido máx [°] (360) | 0 freno / 1 rueda libre después |
| `CPR` | u con signo [%] (15) | tiempo máx [s] (60) | recorrido máx [°] (3600) | marcas para terminar (0 = hasta el tiempo) |
| `PID_STEP` | escalón [°] (obligatorio) | duración [ms] (3000) | 1 = con perfil, 0 = escalón puro | — |

Muestreo: 8 ms (`CPR`: 40 ms), hasta 4000 muestras.

## Respuestas

- `OK <orden>` — el nodo confirmó. `OK <orden> recortado` — aceptada pero se recortó al límite o al máximo.
- `ERR <orden> <motivo>` — motivos: `timeout` (el nodo no respondió tras 3 reintentos), `no_ref` (falta `ZERO`), `limit` (la junta DC ya está en su límite en ese sentido), `fuera_de_limite min..max`, `bad_arg`.

Mensajes espontáneos:

- `LINK MAIN 1` / `LINK AUX 0` — el nodo apareció / dejó de responder.
- `EV MAIN elbow_done`, `EV AUX done`, `EV MAIN limit_base`, `EV AUX link_lost`…
- `FC MAIN base=0 hombro=1 codo=0` / `FC AUX c1=0 c2=0 ventosa=1` — cada vez que cambia un final de carrera.
- `TD <primera> <n> u,cuentas,flags …` — muestras de `TESTDATA` (u en centésimas de %, cuentas con `ENC_SIGN`, flags: 1 = MARK, 2 = FC, 4 = escalón de referencia aplicado). `TDERR <parte> <motivo>` si una parte no llegó. Al final `TDEND id=3 junta=base tipo=STEP dt=8 n=812 partes=26 fallas=0`.
- `EV MAIN test_done` / `test_aborted` (el motivo queda en `test_motivo` de `SX`), `done_base`, `fault_shoulder` (PID cortado por bloqueo o FC), `seek_done`…
- Cada línea `ST` va seguida de una `SX` (v4): `SX cnt_base=… cnt_hombro=… u_base=… u_hombro=… ref_base=… ref_hombro=… obj_base=… obj_hombro=… modo_base=idle|open|test|pos modo_hombro=… test=idle|running|done|aborted test_tipo=… test_junta=… test_id=… test_n=… test_marcas=… test_motivo=… test_dt=… pasos_codo=… seek_codo=… pasos_carrito=… seek_carrito=…`
- `ST main=1 aux=1 ref_main=1 ref_aux=1 base=12.30 hombro=-3.10 codo=45.00 codo_obj=45.00 carrito=100.00 carrito_obj=100.00 pwm_base=40 pwm_hombro=0 mov_base=1 mov_hombro=0 mov_codo=0 mov_carrito=0 tool=0 pump=1 fc_base=0 fc_hombro=0 fc_codo=0 fc_c1=0 fc_c2=0 fc_ventosa=0`

## Seguridad

- **Los finales de carrera no cortan nada.** El carrito puede chocar contra los extremos del riel; probar a baja velocidad (`VEL CARRITO 20`) y con la mano cerca de la alimentación. Para que vuelvan a cortar: `CART_FC_STOP_ENABLE 1` en `AUX_MCU/main/aux_config.h`.
- Base y hombro: con `ZERO` hecho, el MAIN frena la junta si el encoder pasa su límite por software (`DC_SOFT_LIMIT_STOP` en `main_config.h`). Sin `ZERO` no hay ninguna protección. Primeras pruebas con PWM bajo (`DC_DUTY_MAX_PCT` limita el máximo).
- Si el HOST se apaga o se pierde la radio (> 500 ms): el MAIN corta cualquier prueba, frena lo que esté en lazo abierto y detiene el codo; una junta en PID **sigue sosteniendo su posición** si `HOLD_LINK = 1` (por defecto; con 0 se frena). El AUX detiene el carrito y apaga la herramienta. **La bomba queda como estaba.**
- `STOP` frena todo, también lo que estaba en PID (el hombro queda solo con el freno del driver).
- En PID, el FC de la junta (con `FC_STOP = 1`) o un bloqueo cortan el lazo y frenan (`EV MAIN fault_…`).

## Prueba sugerida

1. Encender las tres placas; en la terminal del HOST esperar `LINK MAIN 1` y `LINK AUX 1`.
2. `STATUS` y presionar cada final de carrera a mano: debe aparecer la línea `FC …`.
3. `BASE 30`, observar el sentido y `base=` en `STATUS`, luego `BASE 0`. Si el ángulo baja con PWM positivo, cambiar `BASE_ENC_SIGN`. Repetir con `HOMBRO`.
4. `CODO REL 10` y `CODO REL -10`. Si gira al revés, cambiar `ELBOW_DIR_POSITIVE`.
5. `CARRITO REL 20` a baja velocidad. Si va al revés, cambiar `CART_DIR_POSITIVE`.
6. `TOOL 1` / `TOOL 0`, `PUMP 1` / `PUMP 0`.
7. Llevar el robot a la posición de referencia y `ZERO`; después probar `CODO 45`, `CARRITO 100`.
8. Desenchufar el HOST con algo en movimiento: todo debe detenerse en ~0.5 s (la bomba no).
