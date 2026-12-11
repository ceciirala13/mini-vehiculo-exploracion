# AUX MCU (ESP32) — Plan de código

> **Actualización (2026-11-15):** la página web y el AP `R1_AUX` se **eliminaron**. Ahora el AUX recibe todas las órdenes del HOST por ESP-NOW (`main/link_aux.c`), y los FC del carrito son **solo de lectura** (`CART_FC_STOP_ENABLE 0`, homing deshabilitado). FC1 pasó al GPIO 4. Las secciones 5 y 6 de abajo quedan como historial; el estado vigente está en `../PLAN_INTEGRADO.md` y `../HOST_MCU/COMANDOS.md`.

Responsable de: **carrito** (NEMA + DRV8825), **herramienta** (motor DC sin encoder, L298N canal B), **bomba de vacío** (L298N canal A) y lectura de los **tres finales de carrera** (FC1 y FC2 del carrito y FC de la ventosa).

| Iteración | Qué incluye | Estado |
|---|---|---|
| 1 | Firmware de prueba + página web local (AP `R1_AUX`, http://192.168.4.1) | **Hecho en esta carpeta** |
| 2 | Enlace ESP-NOW con el HOST (mismo núcleo, otra entrada de órdenes) | Planificado abajo |
| 3 | Integración con MAIN/HOST, watchdog de comunicación, ajuste fino | Pendiente |

---

## 1. Pinout (DiagramaElectrico2)

| Función | GPIO | Notas |
|---|---|---|
| Carrito STEP | 21 | DRV8825, paso completo (M0–M2 sin conectar) |
| Carrito DIR | 23 | |
| FC1 carrito (x = 0) | 15 | Entrada con **pull-up interno (fijo)**. GPIO15 es strapping en el ESP32 (en bajo al arrancar solo silencia el log del ROM): no pasa nada si el FC está presionado al encender |
| FC2 carrito (x máx) | 22 | Entrada con **pull-up interno (fijo)** |
| FC ventosa | 27 | Entrada, pull-up interno configurable (`FC_VENTOSA_PULLUP`); solo se lee y muestra |
| Bomba IN1 / IN2 | 25 / 26 | L298N canal A, ENA con jumper, PWM 2 kHz |
| Herramienta IN3 / IN4 | 18 / 19 | L298N canal B, ENB con jumper |

> Los FC del carrito son contactos NA a GND leídos con el pull-up interno: presionado = 0. Actualizar el DiagramaElectrico2 con el pinout del ESP32.

Todo el pinout y los parámetros están en `main/aux_config.h`.

## 2. Estructura del proyecto

```
AUX_MCU/
├── CMakeLists.txt, sdkconfig.defaults      (target esp32, app 1.5 MB)
├── main/
│   ├── aux_config.h    pinout + parámetros (límites, velocidades, mm/vuelta, % fijos, WiFi)
│   ├── main.c          arranque, rutas web, JSON de estado
│   ├── cart.c/.h       carrito: mm ↔ pasos, mover abs/rel, jog, homing, cero, límites
│   ├── actuators.c/.h  herramienta y bomba: ON/OFF a % fijo (+ dirección)
│   └── fc_inputs.c/.h  FC con antirrebote (para mostrar estado)
└── components/
    ├── (drv8825)       movido a ../common/components/drv8825 (compartido con el MAIN)
    ├── l298n/          copia de TestNema sin cambios
    └── webserver_aux/  AP + HTTP genérico (tabla de rutas) + index.html
```

El núcleo (`cart`, `actuators`, `limits`) no sabe de dónde vienen las órdenes: en la iteración 2 `espnow_link` llama a las mismas funciones que hoy llama la página web.

## 3. Carrito

**Unidades**: mm. `pasos/mm = CART_STEPS_PER_REV × CART_MICROSTEPS / CART_MM_PER_REV`. El valor por defecto (40 mm/vuelta, correa GT2 + polea de 20 dientes → 5 pasos/mm) **hay que medirlo**.

**Seguridad en dos niveles**
1. **Hardware (FC)** — la ISR del DRV8825 lee el pin del FC hacia el que se mueve *antes de cada paso*. Si está presionado 2 lecturas seguidas, corta sin dar el paso. Además vigila el FC de atrás: si se presiona, el sentido está invertido (`CART_DIR_POSITIVE` mal) y corta con el evento `dir_inverted`. Siempre se puede salir de un FC presionado.
2. **Software** — una vez fijado el cero, los objetivos se recortan a `[CART_X_MIN_MM, CART_X_MAX_MM]` (0–1200 mm).

**Modos (máquina de estados en la tarea `cart`, 20 ms)**

```
IDLE ──move/rel──▶ MOVE ──llega / FC / stop──▶ IDLE
IDLE ──jog(±1)──▶ JOG  ──jog(0) / sin refresco 400 ms / FC / límite──▶ IDLE
IDLE ──home──▶ HOME_SEEK (−x a 20 mm/s hasta FC1)
                 └─ FC1 ▶ x = 0 ▶ HOME_BACKOFF (+5 mm) ▶ IDLE (home_ok)
                 └─ timeout / stop / otro FC ▶ IDLE (home_fail)
```

**Cero**: dos formas, como pide el contexto — *Fijar cero* (la posición actual pasa a ser x = 0, para el cero global que dispara el HOST) u *Homing* contra FC1. Sin cero solo se permiten jog y movimientos relativos (los absolutos devuelven `no_ref`).

**Eventos** (para la página y luego para el HOST): `done, stopped, limit_fc1, limit_fc2, dir_inverted, soft_limit, no_ref, home_ok, home_fail, jog_timeout`.

## 4. Herramienta y bomba

ON/OFF a un % de PWM fijo (`TOOL_PCT_DEFAULT`, `PUMP_PCT_DEFAULT`) y dirección fija (`*_DIR_DEFAULT`). La página permite cambiar % y sentido en caliente solo para la prueba; el HOST solo mandará ON/OFF. Ambos canales comparten el timer LEDC 0 (misma frecuencia).

## 5. Página web de prueba (iteración 1)

AP `R1_AUX` / `12345678`, canal 1 → http://192.168.4.1. Mismo estilo que la página de TestNema, sin three.js (ahorra ~150 kB): un riel 2D con el carrito, el objetivo y los FC.

- **Carrito**: jog mantenido (botones o flechas ← →), velocidad mm/s, ir a posición, ±1/10/100 mm, homing, fijar cero, detener.
- **Herramienta / Bomba**: encender/apagar, % de PWM, sentido.
- **FC**: tres indicadores siempre visibles (rojo = presionado; ventosa en verde).
- **Parar todo** y registro de eventos.
- **Modo demo**: abrir `components/webserver_aux/index.html` directo en el navegador (o con `?demo`) simula el ESP32, para revisar la interfaz sin hardware.

API (POST con cuerpo de texto, GET `/api/status` → JSON):

| Ruta | Cuerpo |
|---|---|
| `/api/cart/move` | x absoluto en mm |
| `/api/cart/rel` | Δx en mm con signo |
| `/api/cart/jog` | `1`, `-1` o `0` (reenviar cada 150 ms mientras se mantiene) |
| `/api/cart/speed` | mm/s |
| `/api/cart/stop`, `/zero`, `/home` | `1` |
| `/api/tool/run`, `/api/pump/run` | `0` / `1` |
| `/api/tool/speed`, `/api/pump/speed` | % |
| `/api/tool/dir`, `/api/pump/dir` | `0` / `1` |
| `/api/stop` | `1` (todo) |

## 6. ESP-NOW (iteración 2) — propuesta

- **Topología**: HOST ↔ AUX y HOST ↔ MAIN (estrella; AUX y MAIN no necesitan hablarse). MAC de los pares en `aux_config.h`.
- **Canal**: el mismo para los tres. Si se mantiene la página web en paralelo, el AP fija el canal (`WIFI_CHANNEL`); el HOST y el MAIN deben usar ese canal.
- **Mensajes**: struct empaquetado con cabecera común, compartido en un `r1_protocol.h` para los tres MCU:

```c
typedef struct __attribute__((packed)) {
  uint8_t  magic;      // 0xA5
  uint8_t  version;
  uint8_t  type;       // r1_msg_type_t
  uint8_t  seq;
} r1_hdr_t;

// HOST -> AUX
R1_AUX_CMD      { hdr; uint8_t cmd; float value; }   // cmd: CART_MOVE, CART_STOP, CART_ZERO,
                                                      //      CART_HOME, CART_SPEED, TOOL, PUMP, STOP_ALL
R1_HEARTBEAT    { hdr; }
// AUX -> HOST (20 Hz y ante cada evento)
R1_AUX_STATUS   { hdr; float pos_mm; uint8_t mode, flags /*ref, moving, tool, pump*/,
                  fc_mask, event; uint8_t event_seq; }
R1_ACK          { hdr; uint8_t ack_seq, result; }
```

- **Recepción**: el callback de ESP-NOW (tarea WiFi) solo copia el paquete a una cola; una tarea `link` lo valida (magic, version, largo) y llama a `cart_*` / `act_*`.
- **Watchdog**: si no llega nada del HOST en ~500 ms (heartbeat incluido) → `cart_stop()` y, a decidir, apagar herramienta y bomba.
- **Rango**: el HOST manda posiciones absolutas del carrito en mm (0–1200); el recorte por software queda en el AUX.

## 7. Prueba recomendada (con el carro desacoplado primero)

1. Flashear: `idf.py set-target esp32`, `idf.py -p COMx flash monitor`.
2. Conectarse a `R1_AUX` y abrir http://192.168.4.1.
3. **FC**: presionar cada uno con la mano y ver que el indicador cambie (si están al revés, cablearlos como NA a GND o cambiar `FC_ACTIVE_LEVEL`).
4. **Sentido**: jog +x un instante. Si va hacia FC1, poner `CART_DIR_POSITIVE` en 0.
5. **Corte por FC**: jog lento hacia cada FC y presionarlo a mano → debe frenar y registrar `limit_fc1/2`.
6. **Escala**: fijar cero, mover +100 mm, medir con regla y corregir `CART_MM_PER_REV`.
7. **Homing**: comprobar que termina en x = 5 mm con `home_ok`.
8. **Herramienta y bomba**: ON/OFF, % y sentido; elegir los % definitivos y escribirlos en `aux_config.h`.

## 8. Pendientes / a confirmar

- `CART_MM_PER_REV` real (correa, husillo o cremallera) y si se usará microstepping.
- Si los FC llevan filtro RC (cables largos junto al motor → ruido).
- Velocidad máxima del carrito sin perder pasos (no hay rampa de aceleración; si hace falta, agregarla en el driver).
- Polaridad de la bomba y si la herramienta debe girar en un solo sentido.
- Qué hacer con herramienta y bomba si se pierde el enlace ESP-NOW.
- **No se compiló con ESP-IDF** (no estaba disponible aquí): se verificó la sintaxis con cabeceras simuladas y la página en un navegador. Probar `idf.py build` (ESP-IDF ≥ 5.3, por los componentes `esp_driver_*`).
