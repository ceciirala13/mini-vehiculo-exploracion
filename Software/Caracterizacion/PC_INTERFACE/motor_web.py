"""Interfaz web local para caracterizar un motor de rueda del rover (version de un motor de r1_web.py).

    python motor_web.py                    # abre http://127.0.0.1:8080
    python motor_web.py --port SIM         # motor simulado, sin hardware
    python motor_web.py --port COM5 --http 8080
    python motor_web.py --lan              # escucha en todas las interfaces (SIN autenticacion)

No hace falta el WiFi del rover: el navegador habla con este programa (en la misma PC) y este programa
habla por el USB nativo con el ESP32-S3 (el mismo puerto de flasheo).

Pruebas: STEP y RAMP (lazo abierto), CPR (calibracion del encoder), PID_STEP (posicion a lazo cerrado),
VEL_STEP (velocidad a lazo cerrado) y control de velocidad continuo (VEL).
Solo usa la biblioteca estandar + pyserial (y numpy/scipy para el analisis).

Seguridad:
  - Al conectar manda WATCHDOG 1000: si este programa se cuelga o se cierra, el ESP32 frena el motor.
  - El navegador manda /api/ping cada 300 ms. Si deja de hacerlo (pestana cerrada o colgada) por mas
    de 1.5 s, este programa manda STOP y deja de mandar PING (el watchdog del ESP32 tambien actua).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import queue
import re
import threading
import time
import webbrowser
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import motor_serial
from motor_serial import MotorLink

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
RUNS = os.path.join(HERE, "runs")
PARAMS_FILE = os.path.join(HERE, "motor_params.json")
BROWSER_TIMEOUT_S = 1.5
J = "MOTOR"

# Primer token permitido en /api/cmd (el firmware valida el resto)
ALLOWED = {"PING", "WATCHDOG", "HELP", "STATUS", "STREAM", "ZERO", "STOP", "PARAM", "PARAMS", "PARAMSAVE",
           "TEST", "TESTABORT", "MARK", "TESTDATA", "VEL"}

FF_PARAMS = ("KFF_V", "KFF_A")


def default_params() -> dict:
    from motor_sim import motor_defaults

    return {
        J: {**motor_defaults(), "FF_ON": True, "modelo": {}},
        "config": {"enviar_al_conectar": True},
        "_nota": ("Valores que la PC manda al ESP32 (PARAM). Rueda trasera del rover: encoder Hall 11 PPR, "
                  "reduccion 1:45 -> CPR 1980 cuentas por vuelta de rueda. Angulos en grados de rueda."),
    }


class Bridge:
    def __init__(self) -> None:
        self.link = MotorLink()
        self.lock = threading.RLock()
        self.state: dict = {}
        self.last_st = 0.0
        self.log: deque = deque(maxlen=400)
        self.clients: list[queue.Queue] = []
        self.last_ping = 0.0
        self.browser_stop_sent = False
        self._last_state_push = 0.0
        self._last_conn_push = 0.0
        self._td: dict | None = None
        self._td_done = threading.Event()
        self.last_test_args = ""
        self.params = self._load_params()
        threading.Thread(target=self._pump, daemon=True).start()
        threading.Thread(target=self._pinger, daemon=True).start()

    # --- parametros -------------------------------------------------------------------------------
    def _load_params(self) -> dict:
        p = default_params()
        try:
            with open(PARAMS_FILE) as f:
                saved = json.load(f)
            for k, v in saved.items():
                if isinstance(v, dict) and isinstance(p.get(k), dict):
                    p[k].update(v)
                else:
                    p[k] = v
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as e:
            print(f"motor_params.json invalido ({e}): valores por defecto")
        return p

    def save_params(self) -> None:
        with open(PARAMS_FILE, "w") as f:
            json.dump(self.params, f, indent=2, sort_keys=True)

    def push_params(self, names=None) -> int:
        n = 0
        for k, v in self.params[J].items():
            if k.startswith("_") or k == "modelo" or isinstance(v, bool) or not isinstance(v, (int, float)):
                continue
            if names and k not in names:
                continue
            if k in FF_PARAMS and self.params[J].get("FF_ON") is False:
                v = 0.0   # Prealimentacion desactivada: se guardan los valores pero se manda 0
            self.send(f"PARAM {k} {v:g}")
            n += 1
            time.sleep(0.01)
        return n

    # --- conexion ---------------------------------------------------------------------------------
    def connect(self, port: str) -> None:
        with self.lock:
            self.link.connect(port)
            self.state = {}
            self.last_st = 0.0
        self.last_ping = time.monotonic()
        self.browser_stop_sent = False
        self._log("PC", f"Conectado a {port}")
        for line in ("WATCHDOG 1000", "STREAM 20", "STATUS"):
            self.send(line)
        if self.params.get("config", {}).get("enviar_al_conectar", True):
            threading.Thread(target=self.push_params, daemon=True).start()
        self.broadcast("conn", self.conn_info())

    def disconnect(self) -> None:
        if self.link.connected:
            try:
                self.link.send("STOP")
                self.link.send("WATCHDOG 0")
                self.link.send("STREAM 0")
            except Exception:  # noqa: BLE001
                pass
        self.link.disconnect()
        self._log("PC", "Desconectado")
        self.broadcast("conn", self.conn_info())

    def conn_info(self) -> dict:
        return {"connected": self.link.connected, "port": self.link.port_name,
                "mcu": self.link.connected and time.monotonic() - self.last_st < 1.5}

    def send(self, line: str) -> None:
        self.link.send(line)
        if line.split()[0].upper() not in ("PING", "STATUS"):
            self._log("TX", line)

    # --- eventos al navegador ---------------------------------------------------------------------
    def broadcast(self, kind: str, data) -> None:
        msg = f"event: {kind}\ndata: {json.dumps(data)}\n\n"
        for q in list(self.clients):
            try:
                q.put_nowait(msg)
            except queue.Full:
                pass

    def _log(self, kind: str, text: str) -> None:
        item = {"t": time.strftime("%H:%M:%S"), "kind": kind, "text": text}
        self.log.append(item)
        self.broadcast("log", item)

    # --- lectura del ESP32 ------------------------------------------------------------------------
    def _pump(self) -> None:
        while True:
            time.sleep(0.02)
            now = time.monotonic()
            if now - self._last_conn_push >= 1.0:
                self._last_conn_push = now
                self.broadcast("conn", self.conn_info())
            if not self.link.connected:
                continue
            for m in self.link.poll():
                self._handle(m)
            if now - self._last_state_push >= 0.1 and self.state:
                self._last_state_push = now
                self.broadcast("state", self.state)

    def _handle(self, m: dict) -> None:
        k = m["kind"]
        if k == "ST":
            if not self.last_st or time.monotonic() - self.last_st >= 1.5:
                self.last_st = time.monotonic()
                self.broadcast("conn", self.conn_info())
            self.last_st = time.monotonic()
            self.state.update(m["data"])
            return
        if k == "TD":
            if self._td is not None:
                for i, s in enumerate(m["samples"]):
                    self._td["samples"][m["start"] + i] = s
            return
        if k == "TDEND":
            if self._td is not None:
                self._td["end"] = m["data"]
                self._td_done.set()
            return
        if k == "EV":
            self.broadcast("ev", {"node": m["node"], "name": m["name"]})
        elif k == "CLOSED":
            self._log("PC", f"Puerto cerrado: {m['text']}")
            self.broadcast("conn", self.conn_info())
        self._log(k, m.get("raw", m.get("text", "")))

    def _pinger(self) -> None:
        while True:
            time.sleep(0.3)
            if not self.link.connected:
                continue
            fresh = time.monotonic() - self.last_ping < BROWSER_TIMEOUT_S
            try:
                if fresh:
                    self.link.send("PING")
                    self.browser_stop_sent = False
                elif not self.browser_stop_sent:
                    self.browser_stop_sent = True
                    self.link.send("STOP")
                    self._log("PC", "El navegador dejo de responder: STOP")
            except Exception:  # noqa: BLE001
                pass

    # --- datos de pruebas -------------------------------------------------------------------------
    def fetch_test(self, timeout: float = 60.0) -> dict:
        if self.state.get("test") == "running":
            raise RuntimeError("La prueba sigue en curso")
        self._td = {"samples": {}, "end": None}
        self._td_done.clear()
        self.send("TESTDATA")
        if not self._td_done.wait(timeout):
            self._td = None
            raise RuntimeError("No llego TDEND (revisar el cable USB)")
        td = self._td
        end = td["end"]
        n = int(end.get("n", 0))
        missing = [i for i in range(n) if i not in td["samples"]]
        if missing:
            # Pide de nuevo las partes que faltan
            parts = sorted({i // 32 for i in missing})
            self._td_done.clear()
            self.send(f"TESTDATA {parts[0]} {parts[-1]}")
            self._td_done.wait(30)
            missing = [i for i in range(n) if i not in td["samples"]]
        self._td = None
        if missing:
            raise RuntimeError(f"Faltan {len(missing)} muestras de {n}")
        p = self.params[J]
        meta = {
            "junta": "motor", "tipo": end.get("tipo"), "dt_ms": end.get("dt"), "n": n,
            "test_id": end.get("id"), "cpr": p["CPR"], "gear": p["GEAR"], "args": self.last_test_args,
            "fecha": datetime.now().isoformat(timespec="seconds"),
        }
        name = f"{datetime.now():%Y%m%d_%H%M%S}_motor_{end.get('tipo')}.csv"
        import motor_ident

        motor_ident.save_run(os.path.join(RUNS, name), meta, [td["samples"][i] for i in range(n)])
        self._log("PC", f"Prueba guardada en runs/{name} ({n} muestras)")
        return {"run": name}


BR: Bridge


def run_analysis(name: str) -> dict:
    import motor_ident

    path = os.path.join(RUNS, os.path.basename(name))
    run = motor_ident.load_run(path)
    cur = dict(BR.params[J])
    cur["_modelo"] = BR.params[J].get("modelo") or None
    res = motor_ident.analyze(run, cur)
    res["joint"] = J
    res["name"] = name
    res["meta"] = run["meta"]
    return res


# =================================================================================================
# HTTP
# =================================================================================================
class Handler(BaseHTTPRequestHandler):
    server_version = "MotorWeb/1.0"

    def log_message(self, fmt, *args):  # Silencioso
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _body(self) -> dict:
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        try:
            return json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return {}

    def _static(self, path: str):
        if path in ("", "/"):
            path = "/index.html"
        full = os.path.realpath(os.path.join(WEB, path.lstrip("/")))
        if not full.startswith(os.path.realpath(WEB)) or not os.path.isfile(full):
            self.send_error(404)
            return
        ctype = {".html": "text/html; charset=utf-8", ".js": "application/javascript",
                 ".css": "text/css", ".svg": "image/svg+xml"}.get(os.path.splitext(full)[1],
                                                                  "application/octet-stream")
        with open(full, "rb") as f:
            data = f.read()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):  # noqa: N802
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/api/events":
            return self._sse()
        if u.path == "/api/state":
            return self._json({**BR.conn_info(), "state": BR.state, "log": list(BR.log)[-150:],
                               "params": BR.params})
        if u.path == "/api/ports":
            return self._json([{"dev": d, "desc": s} for d, s in motor_serial.list_ports()])
        if u.path == "/api/params":
            return self._json(BR.params)
        if u.path == "/api/runs":
            os.makedirs(RUNS, exist_ok=True)
            items = sorted(os.listdir(RUNS), reverse=True)
            return self._json([x for x in items if x.endswith(".csv")])
        if u.path == "/api/run":
            try:
                return self._json(run_analysis(q.get("name", [""])[0]))
            except Exception as e:  # noqa: BLE001
                return self._json({"error": str(e)}, 400)
        return self._static(u.path)

    def do_POST(self):  # noqa: N802
        u = urlparse(self.path)
        b = self._body()
        try:
            if u.path == "/api/ping":
                BR.last_ping = time.monotonic()
                return self._json({"ok": True})
            if u.path == "/api/connect":
                BR.connect(str(b.get("port", "")))
                return self._json({"ok": True})
            if u.path == "/api/disconnect":
                BR.disconnect()
                return self._json({"ok": True})
            if not BR.link.connected and u.path not in ("/api/params", "/api/design", "/api/design_vel"):
                return self._json({"error": "No conectado"}, 409)
            if u.path == "/api/cmd":
                line = re.sub(r"[\r\n]", " ", str(b.get("line", ""))).strip()
                if not line or line.split()[0].upper() not in ALLOWED:
                    return self._json({"error": "Comando no permitido"}, 400)
                tok = line.upper().split()
                if tok[0] == "TEST" and len(tok) >= 2:
                    BR.last_test_args = " ".join(tok[2:])
                BR.send(line)
                return self._json({"ok": True})
            if u.path == "/api/test/fetch":
                r = BR.fetch_test()
                return self._json({**r, "analysis": run_analysis(r["run"])})
            if u.path == "/api/params":
                # {MOTOR: {NOMBRE: valor, modelo: {...}}, config: {...}, push: bool}
                push = bool(b.pop("push", False))
                names = []
                for j, vals in b.items():
                    if j not in BR.params or not isinstance(vals, dict):
                        continue
                    bad = [k for k, v in vals.items() if k != "modelo" and (v is None or (
                        isinstance(v, float) and not math.isfinite(v)))]
                    if bad:
                        return self._json({"error": f"Valores invalidos: {', '.join(bad)}"}, 400)
                    for k, v in vals.items():
                        if k == "modelo" and isinstance(v, dict):
                            BR.params[j].setdefault("modelo", {}).update(v)
                        elif isinstance(v, bool):
                            BR.params[j][k] = v
                            if j == J and k == "FF_ON":   # Prealimentacion: reenviar KFF_V / KFF_A (o 0)
                                names.extend(FF_PARAMS)
                        elif isinstance(v, (int, float)):
                            BR.params[j][k] = float(v)
                            if j == J:
                                names.append(k)
                BR.save_params()
                if push and BR.link.connected and names:
                    threading.Thread(target=BR.push_params, args=(names,), daemon=True).start()
                return self._json({"ok": True, "params": BR.params})
            if u.path == "/api/params/push":
                threading.Thread(target=BR.push_params, daemon=True).start()
                return self._json({"ok": True})
            if u.path == "/api/design":
                import motor_ident

                mdl = dict(BR.params[J].get("modelo") or {})
                mdl.update({k: float(b[k]) for k in ("K", "tau", "u0") if k in b})
                if not mdl.get("K") or not mdl.get("tau"):
                    return self._json({"error": "Falta el modelo (K y tau): correr STEP y Aplicar sugeridos"}, 400)
                d = motor_ident.design_pid(mdl["K"], mdl["tau"], mdl.get("u0", 0.0),
                                           float(b.get("u_max", BR.params[J]["U_MAX"])),
                                           float(b.get("step", 90.0)), float(BR.params[J]["TOL"]),
                                           float(b.get("os_max", 10.0)))
                d["modelo"] = mdl
                return self._json(d)
            if u.path == "/api/design_vel":
                import motor_ident

                mdl = dict(BR.params[J].get("modelo") or {})
                mdl.update({k: float(b[k]) for k in ("K", "tau", "u0") if k in b})
                if not mdl.get("K") or not mdl.get("tau"):
                    return self._json({"error": "Falta el modelo (K y tau): correr STEP y Aplicar sugeridos"}, 400)
                p = BR.params[J]
                d = motor_ident.design_vel(mdl["K"], mdl["tau"], mdl.get("u0", 0.0),
                                           float(b.get("u_max", p["U_MAX"])), float(b.get("step", 360.0)),
                                           float(b.get("os_max", 10.0)), int(p.get("VEL_N", 5)),
                                           float(p["CPR"]), float(p["GEAR"]), p.get("FF_ON", True) is not False)
                d["modelo"] = mdl
                return self._json(d)
        except Exception as e:  # noqa: BLE001
            return self._json({"error": str(e)}, 500)
        self.send_error(404)

    def _sse(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        q: queue.Queue = queue.Queue(maxsize=500)
        BR.clients.append(q)
        try:
            self.wfile.write(f"event: conn\ndata: {json.dumps(BR.conn_info())}\n\n".encode())
            self.wfile.flush()
            while True:
                try:
                    msg = q.get(timeout=5)
                except queue.Empty:
                    msg = ": keepalive\n\n"
                self.wfile.write(msg.encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            if q in BR.clients:
                BR.clients.remove(q)


def main() -> None:
    global BR
    ap = argparse.ArgumentParser(description="Interfaz web local para caracterizar un motor del rover")
    ap.add_argument("--port", help="Puerto del ESP32 (o SIM) para conectar al arrancar")
    ap.add_argument("--http", type=int, default=8080, help="Puerto HTTP (8080)")
    ap.add_argument("--lan", action="store_true", help="Escuchar en todas las interfaces (sin autenticacion)")
    ap.add_argument("--no-browser", action="store_true", help="No abrir el navegador")
    a = ap.parse_args()
    BR = Bridge()
    if a.port:
        BR.connect(a.port)
    addr = "0.0.0.0" if a.lan else "127.0.0.1"
    srv = ThreadingHTTPServer((addr, a.http), Handler)
    srv.daemon_threads = True
    url = f"http://127.0.0.1:{a.http}/"
    print(f"Interfaz de caracterizacion en {url}  (Ctrl+C para salir)")
    if a.lan:
        print("ATENCION: --lan expone el control del motor a la red local sin autenticacion")
    if not a.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        BR.disconnect()


if __name__ == "__main__":
    main()
