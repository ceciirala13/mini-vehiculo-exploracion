"""Conexion con el ESP32-S3 del rover (USB nativo, protocolo de texto del README).

Sin interfaz grafica: se puede usar desde scripts.

    from motor_serial import MotorLink
    m = MotorLink()
    m.connect("COM5")          # o "SIM" para el motor simulado (no hace falta hardware ni pyserial)
    m.send("TEST STEP 30 1000")
    while True:
        for msg in m.poll():   # mensajes recibidos: dict con 'kind' y datos
            print(msg)

Cada mensaje de poll() es un dict:
    {'kind': 'ST',    'data': {'cnt': 1234, 'deg': 224.3, 'vel': 0.0, 'u': 0.0, 'modo': 'idle', ...}}
    {'kind': 'OK',    'text': 'TEST'}          {'kind': 'ERR', 'text': 'TEST busy'}
    {'kind': 'EV',    'node': 'MCU', 'name': 'test_done'}
    {'kind': 'TD',    'start': 0, 'samples': [(u_pct, counts, flags, ref), ...]}
    {'kind': 'TDEND', 'data': {'id': 3, 'tipo': 'STEP', 'dt': 8, 'n': 812, ...}}
    {'kind': 'PRM',   'data': {'CPR': 1980.0, ...}}
    {'kind': 'INFO',  'text': ...}   (lineas '#' = logs del firmware, y cualquier otra)
    {'kind': 'CLOSED', 'text': motivo}

El motor simulado (puerto "SIM") esta en motor_sim.py.
"""

from __future__ import annotations

import queue
import threading

SIM_PORT = "SIM"


def list_ports() -> list[tuple[str, str]]:
    """[(dispositivo, descripcion)]. Siempre incluye el motor simulado al final."""
    ports = []
    try:
        from serial.tools import list_ports as lp

        for p in sorted(lp.comports(), key=lambda p: p.device):
            ports.append((p.device, p.description or ""))
    except ImportError:
        pass
    ports.append((SIM_PORT, "Motor simulado (sin hardware)"))
    return ports


def _num(text: str):
    try:
        if any(c in text for c in ".eE") or text in ("nan", "inf", "-inf"):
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
    if head in ("ST", "PRM"):
        return {"kind": head, "data": _kv(tok[1:])}
    if head == "TD" and len(tok) >= 3:
        samples = []
        for t in tok[3:]:
            try:
                v = t.split(",")
                ref = int(v[3]) / 100.0 if len(v) > 3 else 0.0
                samples.append((int(v[0]) / 100.0, int(v[1]), int(v[2]), ref))
            except (ValueError, IndexError):
                pass
        return {"kind": "TD", "start": int(tok[1]), "samples": samples}
    if head == "TDEND":
        return {"kind": "TDEND", "data": _kv(tok[1:])}
    if head in ("OK", "ERR"):
        return {"kind": head, "text": " ".join(tok[1:])}
    if head == "EV" and len(tok) >= 3:
        return {"kind": "EV", "node": tok[1], "name": tok[2]}
    return {"kind": "INFO", "text": line}


class MotorLink:
    """Un hilo lee lineas y las deja en una cola; poll() las devuelve ya interpretadas."""

    def __init__(self) -> None:
        self._port = None
        self._rx: queue.Queue = queue.Queue()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._wlock = threading.Lock()
        self.port_name = ""

    @property
    def connected(self) -> bool:
        return self._port is not None

    def connect(self, port: str) -> None:
        self.disconnect()
        if port == SIM_PORT:
            from motor_sim import SimMotor

            self._port = SimMotor()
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
            # DTR/RTS en bajo antes de abrir: que no se reinicie la placa al conectarse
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
                chunk = self._port.read(512)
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

    def send(self, line: str) -> None:
        if self._port is None:
            raise RuntimeError("No conectado")
        with self._wlock:
            self._port.write((line.strip() + "\n").encode())
