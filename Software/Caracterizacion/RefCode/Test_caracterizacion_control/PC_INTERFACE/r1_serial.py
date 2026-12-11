"""Conexion con el HOST del robot R1 (puerto USB nativo, protocolo de texto de HOST_MCU/COMANDOS.md).

Sin interfaz grafica: se puede usar desde scripts.

    from r1_serial import R1Host
    h = R1Host()
    h.connect("COM5")          # o "SIM" para el HOST simulado (no hace falta hardware ni pyserial)
    h.zero()
    h.move("CODO", 45)
    while True:
        for msg in h.poll():   # mensajes recibidos: dict con 'kind' y datos
            print(msg)

Cada mensaje de poll() es un dict:
    {'kind': 'ST',   'data': {'base': 12.3, 'fc_c1': 0, ...}}
    {'kind': 'OK',   'text': 'CODO'}           {'kind': 'ERR', 'text': 'CODO no_ref'}
    {'kind': 'LINK', 'node': 'MAIN', 'up': True}
    {'kind': 'FC',   'node': 'AUX', 'data': {'c1': 0, 'c2': 1, 'ventosa': 0}}
    {'kind': 'EV',   'node': 'MAIN', 'name': 'elbow_done'}
    {'kind': 'LIMITS', 'data': {'carrito': (0.0, 1200.0), ...}}
    {'kind': 'SX',   'data': {...}}            segunda linea de estado (v4: cuentas, u, PID, prueba)
    {'kind': 'TD',   'start': 0, 'samples': [(u_pct, counts, flags), ...]}
    {'kind': 'TDEND','data': {'id': 3, 'junta': 'base', 'tipo': 'STEP', 'dt': 8, 'n': 812, ...}}
    {'kind': 'TDERR','chunk': 4, 'text': 'timeout'}
    {'kind': 'INFO', 'text': ...}   (lineas '#' y cualquier otra)
    {'kind': 'CLOSED', 'text': motivo}

El HOST simulado (puerto "SIM") esta en r1_sim.py.
"""

from __future__ import annotations

import math
import queue
import threading
import time

SIM_PORT = "SIM"
JOINTS = ("CARRITO", "BASE", "HOMBRO", "CODO")

# Limites por defecto (los mismos que r1_protocol.h)
DEFAULT_LIMITS = {
    "CARRITO": (0.0, 1200.0),
    "BASE": (-90.0, 90.0),
    "HOMBRO": (-20.0, 100.0),
    "CODO": (-120.0, 120.0),
}


def list_ports() -> list[tuple[str, str]]:
    """[(dispositivo, descripcion)]. Siempre incluye el HOST simulado al final."""
    ports = []
    try:
        from serial.tools import list_ports as lp

        for p in sorted(lp.comports(), key=lambda p: p.device):
            ports.append((p.device, p.description or ""))
    except ImportError:
        pass
    ports.append((SIM_PORT, "HOST simulado (sin hardware)"))
    return ports


def _num(text: str):
    try:
        if any(c in text for c in ".eE"):
            return float(text)
        return int(text)
    except ValueError:
        return text


def _kv(tokens: list[str]) -> dict:
    out = {}
    for t in tokens:
        if "=" in t:
            k, v = t.split("=", 1)
            out[k] = _num(v)
    return out


def parse_line(line: str) -> dict:
    line = line.strip()
    if not line:
        return {"kind": "INFO", "text": ""}
    tok = line.split()
    head = tok[0]
    if head in ("ST", "SX"):
        return {"kind": head, "data": _kv(tok[1:])}
    if head == "TD" and len(tok) >= 3:
        samples = []
        for t in tok[3:]:
            try:
                u, c, f = t.split(",")
                samples.append((int(u) / 100.0, int(c), int(f)))
            except ValueError:
                pass
        return {"kind": "TD", "start": int(tok[1]), "samples": samples}
    if head == "TDEND":
        return {"kind": "TDEND", "data": _kv(tok[1:])}
    if head == "TDERR" and len(tok) >= 3:
        return {"kind": "TDERR", "chunk": int(tok[1]), "text": tok[2]}
    if head in ("OK", "ERR"):
        return {"kind": head, "text": " ".join(tok[1:])}
    if head == "LINK" and len(tok) >= 3:
        return {"kind": "LINK", "node": tok[1], "up": tok[2] == "1"}
    if head == "FC" and len(tok) >= 2:
        return {"kind": "FC", "node": tok[1], "data": _kv(tok[2:])}
    if head == "EV" and len(tok) >= 3:
        return {"kind": "EV", "node": tok[1], "name": tok[2]}
    if head == "LIMITS":
        data = {}
        for k, v in _kv(tok[1:]).items():
            try:
                lo, hi = str(v).split("..")
                data[k] = (float(lo), float(hi))
            except ValueError:
                pass
        return {"kind": "LIMITS", "data": data}
    return {"kind": "INFO", "text": line}


class R1Host:
    """Conexion con el HOST. Un hilo lee lineas y las deja en una cola; poll() las devuelve ya interpretadas."""

    def __init__(self) -> None:
        self._port = None
        self._rx: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._wlock = threading.Lock()
        self.port_name = ""

    # --- conexion -------------------------------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._port is not None

    def connect(self, port: str) -> None:
        self.disconnect()
        if port == SIM_PORT:
            from r1_sim import SimHost

            self._port = SimHost()
        else:
            try:
                import serial
            except ImportError as e:
                raise RuntimeError("Falta pyserial: pip install pyserial") from e
            # El USB nativo del ESP32-S3 ignora los baudios; timeout corto para que el hilo pueda salir
            s = serial.Serial()
            s.port = port
            s.baudrate = 115200
            s.timeout = 0.1
            s.write_timeout = 0.5
            # DTR/RTS en bajo antes de abrir: que no se reinicie el HOST al conectarse
            s.dtr = False
            s.rts = False
            s.open()
            self._port = s
        self.port_name = port
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._thread = None
        if self._port is not None:
            try:
                self._port.close()
            except Exception:
                pass
        self._port = None

    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._port.read(256)
            except Exception as e:  # cable desenchufado, etc.
                self._rx.put({"kind": "CLOSED", "text": str(e)})
                self._port = None
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", errors="replace").strip("\r ")
                if text:
                    msg = parse_line(text)
                    msg["raw"] = text
                    self._rx.put(msg)

    def poll(self) -> list[dict]:
        out = []
        while True:
            try:
                out.append(self._rx.get_nowait())
            except queue.Empty:
                return out

    # --- envio ----------------------------------------------------------------------------------
    def send(self, line: str) -> None:
        if self._port is None:
            raise RuntimeError("No conectado")
        with self._wlock:
            self._port.write((line.strip() + "\n").encode())

    def ping(self):            self.send("PING")
    def watchdog(self, ms: int): self.send(f"WATCHDOG {int(ms)}")
    def zero(self):            self.send("ZERO")
    def stop(self):            self.send("STOP")
    def status(self):          self.send("STATUS")
    def stream(self, hz: int): self.send(f"STREAM {int(hz)}")
    def limits(self):          self.send("LIMITS")

    def pwm(self, joint: str, pct: float) -> None:
        """BASE u HOMBRO, -100..100 (0 = frenar)."""
        self.send(f"{joint} {pct:.0f}")

    def move(self, joint: str, value: float, rel: bool = False) -> None:
        """CODO [grados] o CARRITO [mm]."""
        self.send(f"{joint} {'REL ' if rel else ''}{value:.2f}")

    def run(self, joint: str, value: float) -> None:
        """Encender (velocidad con signo) o apagar (0) un motor.
        BASE/HOMBRO: % de PWM; CODO: grados/s; CARRITO: mm/s."""
        self.send(f"RUN {joint} {value:g}")

    def speed(self, joint: str, value: float) -> None:
        self.send(f"VEL {joint} {value:.2f}")

    def tool(self, on: bool): self.send(f"TOOL {1 if on else 0}")
    def pump(self, on: bool): self.send(f"PUMP {1 if on else 0}")

    def set_limit(self, joint: str, lo: float, hi: float) -> None:
        self.send(f"LIMIT {joint} {lo:.2f} {hi:.2f}")

    # --- v4: caracterizacion y control ----------------------------------------------------------
    def pos(self, joint: str, deg: float, rel: bool = False) -> None:
        """PID de BASE u HOMBRO a una posicion absoluta (requiere ZERO) o relativa."""
        self.send(f"POS {joint} {'REL ' if rel else ''}{deg:.3f}")

    def pid(self, joint: str, kp: float, ki: float, kd: float) -> None:
        self.send(f"PID {joint} {kp:g} {ki:g} {kd:g}")

    def param(self, joint: str, name: str, value: float) -> None:
        self.send(f"PARAM {joint} {name} {value:g}")

    def param_save(self): self.send("PARAMSAVE")

    def test(self, joint: str, kind: str, *args: float) -> None:
        self.send(f"TEST {joint} {kind} " + " ".join(f"{a:g}" for a in args))

    def test_abort(self): self.send("TESTABORT")
    def mark(self):       self.send("MARK")
    def test_data(self):  self.send("TESTDATA")

    def seek(self, joint: str, speed: float, max_travel: float = 0.0) -> None:
        self.send(f"SEEK {joint} {speed:g} {max_travel:g}")
