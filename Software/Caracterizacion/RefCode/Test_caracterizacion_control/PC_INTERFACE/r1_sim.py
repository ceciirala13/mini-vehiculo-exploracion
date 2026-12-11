"""HOST simulado (puerto "SIM") para Test_caracterizacion_control.

Responde con los mismos comandos y lineas que el firmware (HOST_MCU/COMANDOS.md, protocolo v4) y
reproduce la logica de MAIN_MCU/main/dc_joints.c: modos IDLE / OPEN / TEST / POS, limite de variacion
SLEW, pruebas DIR / RAMP / VELMAP / STEP / CPR / PID_STEP, PID con perfil, zona muerta y gravedad,
y la descarga por partes (TESTDATA -> TD / TDEND).

Los motores DC se simulan con un modelo de primer orden con zona muerta, gravedad (hombro) y encoder
cuantizado, con valores parecidos a los motores reales (JGB37-520 1:810 en la base, 36GP-555 en el
hombro). Asi se puede probar la interfaz, las pruebas y la identificacion sin placas: r1_ident.py
deberia recuperar aproximadamente PLANT[...]["K"] y ["tau"].
"""

from __future__ import annotations

import math
import queue
import threading
import time

DT = 0.008          # Tm del MAIN
PRE_MS, POST_MS, BRAKE_MS, DIR_PRE_MS = 500, 1000, 300, 200
STALL_MS = 1000
CHUNK = 32
BUF_SAMPLES = 4000
CPR_DT_MS = 40

PARAM_NAMES = [
    "CPR", "GEAR", "ENC_SIGN", "MOTOR_SIGN", "KP", "KI", "KD", "U_MAX", "DEADBAND", "TOL", "VMAX",
    "ACCEL", "GRAV", "GRAV_OFS", "TEST_UCAP", "SLEW", "HOLD_LINK", "SETTLE_MS", "STALL_U", "FC_STOP",
    "MM_PER_REV", "KFF_V", "KFF_A",
]
TEST_NAMES = ["NONE", "DIR", "RAMP", "VELMAP", "STEP", "CPR", "PID_STEP"]

DEFAULT_LIMITS = {
    "CARRITO": (0.0, 1200.0),
    "BASE": (-90.0, 90.0),
    "HOMBRO": (-20.0, 100.0),
    "CODO": (-120.0, 120.0),
}


def dc_defaults(cpr: float) -> dict:
    return {
        "CPR": cpr, "GEAR": 1.0, "ENC_SIGN": 1.0, "MOTOR_SIGN": 1.0,
        "KP": 2.0, "KI": 0.5, "KD": 0.05, "U_MAX": 60.0, "DEADBAND": 0.0, "TOL": 0.5,
        "VMAX": 20.0, "ACCEL": 40.0, "GRAV": 0.0, "GRAV_OFS": 0.0, "TEST_UCAP": 40.0,
        "SLEW": 200.0, "HOLD_LINK": 1.0, "SETTLE_MS": 300.0, "STALL_U": 30.0, "FC_STOP": 1.0,
        "KFF_V": 0.0, "KFF_A": 0.0,
    }


# Planta "real" de cada junta: K [grados/s por %], tau [s], zona muerta [%], gravedad [%]
PLANT = {
    # Identificados en el banco (STEP y PID_STEP del 2026-11-25): zona muerta ajustada al PID_STEP,
    # gravedad del hombro todavia sin medir (RAMP en varios angulos)
    "BASE":   {"K": 0.686, "tau": 0.056, "dead": 1.0, "grav": 0.0, "cpr": 35490.0},
    "HOMBRO": {"K": 0.558, "tau": 0.078, "dead": 3.25, "grav": 0.0, "cpr": 46091.5},
}


def sgn(v: float) -> float:
    return 1.0 if v > 0 else (-1.0 if v < 0 else 0.0)


class Plant:
    def __init__(self, K, tau, dead, grav, cpr):
        self.K, self.tau, self.dead, self.grav, self.cpr = K, tau, dead, grav, cpr
        self.theta = 0.0      # grados de junta (verdaderos)
        self.omega = 0.0
        self.offset = 0       # cuentas al hacer ZERO

    def step(self, u: float, coast: bool, dt: float) -> None:
        g = self.grav * math.cos(math.radians(self.theta))
        if u == 0.0 and not coast:
            # Freno del DRV8874: se detiene rapido; con gravedad cae muy despacio
            target, tau = -0.02 * self.K * g, 0.012
        else:
            ue = u - g
            target = 0.0 if abs(ue) < self.dead else self.K * (ue - sgn(ue) * self.dead)
            tau = self.tau
        self.omega = target + (self.omega - target) * math.exp(-dt / tau)   # Exacto para 1er orden
        self.theta += self.omega * dt

    def raw_counts(self) -> int:
        return int(round(self.theta * self.cpr / 360.0))


class PID:
    """Igual que MAIN_MCU/components/pid/pid.c (Euler hacia atras, anti-windup)."""

    def __init__(self):
        self.integral = 0.0
        self.prev_e = 0.0
        self.first = True

    def reset(self):
        self.integral, self.prev_e, self.first = 0.0, 0.0, True

    def update(self, kp, ki, kd, lo, hi, sp, meas, tm):
        e = sp - meas
        up = kp * e
        ud = 0.0 if self.first else (kd / tm) * (e - self.prev_e)
        self.prev_e, self.first = e, False
        ui = min(max(self.integral + ki * tm * e, lo), hi)
        u = up + ui + ud
        if not ((u > hi and e > 0) or (u < lo and e < 0)):
            self.integral = ui
        return min(max(up + self.integral + ud, lo), hi)


class Joint:
    def __init__(self, name: str, joint_label: str):
        self.name = name                 # "base" / "hombro"
        self.label = joint_label         # "BASE" / "HOMBRO"
        pl = PLANT[joint_label]
        self.plant = Plant(pl["K"], pl["tau"], pl["dead"], pl["grav"], pl["cpr"])
        self.P = dc_defaults(pl["cpr"])
        self.lim = list(DEFAULT_LIMITS[joint_label])
        self.mode = "idle"
        self.u = self.u_cmd = 0.0
        self.coast = False
        self.counts = 0
        self.deg = 0.0
        self.pid = PID()
        self.target = self.ref = self.vref = self.aref = 0.0
        self.settle_ms = 0
        self.done_sent = False
        self.stall_counts = 0
        self.stall_ms = 0
        self.fc_prev = False

    def fc(self) -> bool:
        # FC simulado cerca del extremo superior del rango por defecto
        return self.plant.theta >= self.lim[1] - 3.0 if self.label == "BASE" else self.plant.theta >= 97.0


class SimHost:
    def __init__(self) -> None:
        self._out: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._alive = True
        self.lim = dict(DEFAULT_LIMITS)
        self.ref = False
        self.J = {"BASE": Joint("base", "BASE"), "HOMBRO": Joint("hombro", "HOMBRO")}
        # Codo y carrito (steppers, como el simulador anterior)
        self.codo = self.codo_obj = 0.0
        self.cart = self.cart_obj = 0.0
        self.vel_codo, self.vel_cart = 30.0, 50.0
        self._codo_moving = self._cart_moving = False
        self.codo_run = self.cart_run = 0.0
        self.codo_gear = 1.0
        self.mm_per_rev = 40.0
        self.seek = {"CODO": None, "CARRITO": None}   # (vel, start, max)
        self.seek_steps = {"CODO": 0, "CARRITO": 0}
        self.tool = self.pump = self.ventosa = 0
        self.stream_hz = 0
        self._fc_prev = {}
        self.wd_ms = 0
        self._last_line = time.monotonic()
        self._wd_tripped = False
        # Prueba
        self.T = {"state": "idle", "type": "NONE", "joint": "BASE", "id": 0, "reason": "none",
                  "n": 0, "dt": 8, "marks": 0}
        self.buf: list[tuple[float, int, int]] = []
        self._say("# R1 HOST listo (SIMULADO, protocolo v4). HELP para ver los comandos")
        self._say("LINK MAIN 1")
        self._say("LINK AUX 1")
        threading.Thread(target=self._run, daemon=True).start()

    # --- interfaz tipo serial.Serial --------------------------------------------------------------
    def write(self, data: bytes) -> int:
        for line in data.decode(errors="replace").splitlines():
            with self._lock:
                self._cmd(line)
        return len(data)

    def read(self, n: int) -> bytes:
        try:
            return self._out.get(timeout=0.1)
        except queue.Empty:
            return b""

    def close(self) -> None:
        self._alive = False

    def _say(self, text: str) -> None:
        self._out.put((text + "\r\n").encode())

    def _ev(self, node: str, name: str) -> None:
        self._say(f"EV {node} {name}")

    # =============================================================================================
    # Logica del MAIN (dc_joints.c)
    # =============================================================================================
    def _deg(self, j: Joint, counts: int) -> float:
        return counts * 360.0 / (j.P["CPR"] * j.P["GEAR"])

    def _read(self, j: Joint) -> None:
        raw = j.plant.raw_counts() - j.plant.offset
        j.counts = int(j.P["ENC_SIGN"] * raw)
        j.deg = self._deg(j, j.counts)

    def _set_idle(self, j: Joint) -> None:
        j.mode, j.u, j.u_cmd, j.coast = "idle", 0.0, 0.0, False

    def _slew(self, j: Joint, u: float, target: float) -> float:
        rate = j.P["SLEW"]
        if target == 0.0 or rate <= 0:
            return target
        if u != 0.0 and sgn(u) != sgn(target):
            return 0.0
        if abs(target) <= abs(u):
            return target
        step = rate * DT
        return target if abs(target - u) <= step else u + sgn(target) * step

    def _beyond(self, j: Joint, u: float) -> bool:
        return self.ref and ((u > 0 and j.deg >= j.lim[1]) or (u < 0 and j.deg <= j.lim[0]))

    def _stalled(self, j: Joint) -> bool:
        su = j.P["STALL_U"]
        if su <= 0 or abs(j.u) < su:
            j.stall_ms, j.stall_counts = 0, j.counts
            return False
        if abs(j.counts - j.stall_counts) > 2:
            j.stall_counts, j.stall_ms = j.counts, 0
            return False
        j.stall_ms += 8
        return j.stall_ms >= STALL_MS

    def _pos_begin(self, j: Joint) -> None:
        if j.mode not in ("pos", "test"):
            j.ref, j.vref = j.deg, 0.0
            j.pid.reset()
        j.settle_ms, j.done_sent, j.stall_ms, j.stall_counts = 0, False, 0, j.counts

    def _profile(self, j: Joint) -> None:
        v0 = j.vref
        self._profile_step(j)
        acc = j.P["ACCEL"]
        j.aref = min(max((j.vref - v0) / DT, -acc), acc) if acc > 0 and j.vref != 0 else 0.0

    def _profile_step(self, j: Joint) -> None:
        vmax, acc = j.P["VMAX"], j.P["ACCEL"]
        dist = j.target - j.ref
        if vmax <= 0 or dist == 0:
            j.ref, j.vref = j.target, 0.0
            return
        d = sgn(dist)
        if acc > 0:
            v_des = d * min(vmax, math.sqrt(2 * acc * abs(dist)))
            dv = acc * DT
            j.vref = v_des if abs(v_des - j.vref) <= dv else j.vref + sgn(v_des - j.vref) * dv
        else:
            j.vref = d * vmax
        step = j.vref * DT
        if sgn(j.vref) == d and abs(step) >= abs(dist):
            j.ref, j.vref = j.target, 0.0
        else:
            j.ref += step

    def _pid_out(self, j: Joint) -> float:
        """Igual que pid_output() de dc_joints.c: PID + prealimentacion (KFF_V, KFF_A, friccion, gravedad)."""
        P = j.P
        umax, db = P["U_MAX"], P["DEADBAND"]
        ff_fric = j.vref != 0 and P["KFF_V"] > 0
        ff = P["KFF_V"] * j.vref + P["KFF_A"] * getattr(j, "aref", 0.0)
        if ff_fric:
            ff += sgn(j.vref) * db
        if P["GRAV"]:
            ff += P["GRAV"] * math.cos(math.radians(j.deg + P["GRAV_OFS"]))
        ff = min(max(ff, -umax), umax)
        u = j.pid.update(P["KP"], P["KI"], P["KD"], -umax - ff, umax - ff, j.ref, j.deg, DT)
        if not ff_fric and db > 0 and u != 0 and abs(j.ref - j.deg) > P["TOL"]:
            u += sgn(u) * db
        return min(max(u + ff, -umax), umax)

    def _pos_step(self, j: Joint, report: bool) -> bool:
        self._profile(j)
        j.u, j.coast = self._pid_out(j), False
        if self._stalled(j):
            return True
        if report:
            if j.ref == j.target and abs(j.target - j.deg) <= j.P["TOL"]:
                j.settle_ms += 8
                if not j.done_sent and j.settle_ms >= j.P["SETTLE_MS"]:
                    j.done_sent = True
                    self._ev("MAIN", "done_base" if j.label == "BASE" else "done_shoulder")
            else:
                j.settle_ms = 0
        return False

    # --- pruebas ----------------------------------------------------------------------------------
    def _test_end(self, state: str, reason: str) -> None:
        T = self.T
        j = self.J[T["joint"]]
        T["state"], T["reason"] = state, reason
        if T["type"] == "PID_STEP" and state == "done":
            j.mode, j.done_sent = "pos", True
        else:
            self._set_idle(j)
        self._ev("MAIN", "test_done" if state == "done" else "test_aborted")

    def _test_u(self, t: int):
        T, a, b, c, d = self.T, self.T["a"], self.T["b"], self.T["c"], self.T["d"]
        typ = T["type"]
        if typ == "DIR":
            pw = int(b)
            seq = [(DIR_PRE_MS, 0.0), (pw, a), (BRAKE_MS, 0.0), (pw, -a), (BRAKE_MS, 0.0)]
            for dur, u in seq:
                if t < dur:
                    return u, False, False
                t -= dur
            return 0.0, True, False
        if typ == "RAMP":
            n = int(math.ceil(a))
            k = t // int(b)
            if k >= 4 * n:
                return 0.0, t >= 4 * n * int(b) + BRAKE_MS, False
            seg, i = divmod(k, n)
            lvl = float(i + 1) if seg in (0, 2) else float(n - 1 - i)
            lvl = min(lvl, a)
            return (lvl if seg < 2 else -lvl), False, False
        if typ == "VELMAP":
            n = int(math.ceil(a / b))
            dw = int(d)
            per = 2 * dw + 2 * BRAKE_MS
            lvl = t // per
            if lvl >= n:
                return 0.0, True, False
            u = min((lvl + 1) * b, a)
            r = t % per
            if r < dw:
                return u, False, False
            if r < dw + BRAKE_MS:
                return 0.0, False, False
            if r < 2 * dw + BRAKE_MS:
                return -u, False, False
            return 0.0, False, False
        if typ == "STEP":
            on = int(b)
            if t < PRE_MS:
                return 0.0, False, False
            if t < PRE_MS + on:
                return a, False, False
            return 0.0, t >= PRE_MS + on + POST_MS, d != 0
        if typ == "CPR":
            return (0.0, True, False) if t >= b * 1000 else (a, False, False)
        return 0.0, True, False

    def _test_log(self, j: Joint) -> None:
        T = self.T
        if T["t"] < T["next"]:
            return
        T["next"] += T["dt"]
        if len(self.buf) >= BUF_SAMPLES:
            self._test_end("done", "full")
            return
        flags = (1 if T["mark_pending"] else 0) | (2 if j.fc() else 0) | (4 if T["step_on"] else 0)
        T["mark_pending"] = False
        self.buf.append((max(-100.0, min(100.0, j.u)), j.counts, flags))
        T["n"] = len(self.buf)

    def _test_step(self) -> None:
        T = self.T
        j = self.J[T["joint"]]
        t = T["t"]
        fc = j.fc()
        if fc and not j.fc_prev and j.P["FC_STOP"] and T["type"] != "CPR":
            return self._test_end("aborted", "fc")
        if T["type"] != "PID_STEP" and abs(j.deg - T["start"]) > T["c"]:
            return self._test_end("done", "travel")
        if self._beyond(j, j.u):
            return self._test_end("aborted", "limit")
        if self._stalled(j):
            return self._test_end("aborted", "stall")
        if T["type"] == "CPR" and T["d"] > 0 and T["marks"] >= T["d"]:
            return self._test_end("done", "marks")
        if T["type"] == "PID_STEP":
            if not T["step_on"] and t >= PRE_MS:
                T["step_on"] = True
                j.target = T["start"] + T["a"]
                if T["c"] == 0:
                    j.ref, j.vref = j.target, 0.0
            if t >= PRE_MS + T["b"]:
                return self._test_end("done", "none")
            if self._pos_step(j, False):
                return self._test_end("aborted", "stall")
        else:
            ut, end, coast = self._test_u(t)
            if end:
                return self._test_end("done", "none")
            j.u = ut if T["type"] == "STEP" else self._slew(j, j.u, ut)
            j.coast = coast
        self._test_log(j)
        T["t"] += 8

    def _ctrl_tick(self) -> None:
        for j in self.J.values():
            # La planta avanza con la salida del ciclo anterior
            j.plant.step(j.P["MOTOR_SIGN"] * j.u, j.coast, DT)
            self._read(j)
        for j in self.J.values():
            fc = j.fc()
            if j.mode == "open":
                if self._beyond(j, j.u_cmd):
                    self._set_idle(j)
                    self._ev("MAIN", "limit_base" if j.label == "BASE" else "limit_shoulder")
                else:
                    j.u = self._slew(j, j.u, j.u_cmd)
            elif j.mode == "test":
                if self.T["state"] == "running" and self.T["joint"] == j.label:
                    self._test_step()
                else:
                    self._set_idle(j)
            elif j.mode == "pos":
                fc_hit = fc and not j.fc_prev and j.P["FC_STOP"]
                if fc_hit or self._pos_step(j, True):
                    self._set_idle(j)
                    self._ev("MAIN", "fault_base" if j.label == "BASE" else "fault_shoulder")
            j.fc_prev = fc

    def _test_start(self, label: str, typ: str, a: float, b: float, c: float, d: float) -> str:
        if self.T["state"] == "running":
            return "busy"
        j = self.J[label]
        cap = j.P["TEST_UCAP"]
        res = "ok"
        if typ == "DIR":
            a = abs(a or 15.0); b = b if b > 0 else 300.0; c = c if c > 0 else 90.0
        elif typ == "RAMP":
            a = abs(a or cap); b = b if b > 0 else 100.0; c = c if c > 0 else 180.0
        elif typ == "VELMAP":
            a = abs(a or cap); b = b if b > 0 else 10.0; c = c if c > 0 else 360.0; d = d if d > 0 else 1000.0
        elif typ == "STEP":
            a = a or cap / 2; b = b if b > 0 else 1000.0; c = c if c > 0 else 360.0
        elif typ == "CPR":
            a = a or 15.0; b = b if b > 0 else 60.0; c = c if c > 0 else 3600.0
        elif typ == "PID_STEP":
            if a == 0 or abs(a) > 180:
                return "bad_arg"
            b = b if b > 0 else 3000.0
        if typ != "PID_STEP" and abs(a) > cap:
            a, res = math.copysign(cap, a), "clipped"
        if typ == "VELMAP" and b > a:
            b = a
        for other in self.J.values():
            if other is not j:
                self._set_idle(other)
        self._read(j)
        if typ == "PID_STEP":
            if j.mode != "pos":
                self._pos_begin(j)
            j.ref = j.target = j.deg
            j.vref, j.settle_ms = 0.0, 0
        else:
            j.u = j.u_cmd = 0.0
        j.mode, j.stall_ms, j.stall_counts, j.fc_prev = "test", 0, j.counts, j.fc()
        self.buf = []
        self.T.update({"state": "running", "type": typ, "joint": label, "id": (self.T["id"] + 1) % 256,
                       "reason": "none", "a": a, "b": b, "c": c, "d": d, "t": 0, "n": 0,
                       "dt": CPR_DT_MS if typ == "CPR" else 8, "next": 0, "marks": 0,
                       "mark_pending": False, "start": j.deg, "step_on": False})
        return res

    def _stop_dc(self, reason: str) -> None:
        if self.T["state"] == "running":
            self._test_end("aborted", reason)
        for j in self.J.values():
            self._set_idle(j)

    # =============================================================================================
    # Comandos (host_cmd.c)
    # =============================================================================================
    def _reply(self, what: str, r: str) -> None:
        if r == "ok":
            self._say(f"OK {what}")
        elif r == "clipped":
            self._say(f"OK {what} recortado")
        else:
            self._say(f"ERR {what} {r}")

    def _stop_all(self) -> None:
        self._stop_dc("stop")
        self.codo_obj, self.cart_obj = self.codo, self.cart
        self._codo_moving = self._cart_moving = False
        self.codo_run = self.cart_run = 0.0
        self.seek = {"CODO": None, "CARRITO": None}
        self.tool = 0

    def _cmd(self, line: str) -> None:
        t = line.strip().upper().replace(",", " ").split()
        if not t:
            return
        c = t[0]

        def num(i, default=None):
            try:
                v = float(t[i])
                return v if math.isfinite(v) else default
            except (IndexError, ValueError):
                return default

        self._last_line = time.monotonic()
        self._wd_tripped = False
        testing = self.T["state"] == "running"
        if c == "PING":
            pass
        elif c == "WATCHDOG":
            v = num(1)
            if v is None or v < 0 or 0 < v < 200 or v > 60000:
                self._say("ERR WATCHDOG uso: WATCHDOG <ms> (0 = apagado, 200..60000)")
                return
            self.wd_ms = int(v)
            self._say("OK WATCHDOG")
        elif c in ("HELP", "?"):
            self._say("# Simulador: mismos comandos que COMANDOS.md (v4)")
        elif c == "STATUS":
            self._status()
        elif c == "STREAM":
            v = num(1)
            if v is None:
                self._say("ERR STREAM uso: STREAM <hz>")
                return
            self.stream_hz = max(0, min(20, int(v)))
            self._say("OK STREAM")
        elif c == "ZERO":
            self._stop_dc("stop")
            for j in self.J.values():
                j.plant.offset = j.plant.raw_counts()
                self._read(j)
            self.codo = self.codo_obj = self.cart = self.cart_obj = 0.0
            self._codo_moving = self._cart_moving = False
            self.codo_run = self.cart_run = 0.0
            self.ref = True
            self._say("OK ZERO")
            self._ev("MAIN", "zero_ok")
        elif c == "STOP":
            self._stop_all()
            self._say("OK STOP")
            self._ev("MAIN", "stopped")
        elif c in ("BASE", "HOMBRO") or (c == "RUN" and len(t) > 1 and t[1] in ("BASE", "HOMBRO")):
            name = c if c != "RUN" else t[1]
            v = num(1 if c != "RUN" else 2)
            what = c if c != "RUN" else "RUN"
            if v is None or not -100 <= v <= 100:
                self._say(f"ERR {what} uso: {name} <pwm% -100..100>")
                return
            j = self.J[name]
            if testing:
                return self._reply(what, "busy")
            if v == 0:
                self._set_idle(j)
                return self._reply(what, "ok")
            if self._beyond(j, v):
                self._set_idle(j)
                return self._reply(what, "limit")
            if j.mode != "open":
                j.u = 0.0
            j.mode, j.u_cmd, j.coast = "open", v, False
            self._reply(what, "ok")
        elif c in ("CODO", "CARRITO", "CARRO"):
            jn = "CODO" if c == "CODO" else "CARRITO"
            rel = len(t) > 1 and t[1] == "REL"
            v = num(2 if rel else 1)
            if v is None:
                self._say(f"ERR {jn} uso: {jn} <valor> | {jn} REL <delta>")
                return
            lo, hi = self.lim[jn]
            if not rel:
                if not lo <= v <= hi:
                    self._say(f"ERR {jn} fuera_de_limite {lo:.1f}..{hi:.1f}")
                    return
                if not self.ref:
                    return self._reply(jn, "no_ref")
            if jn == "CODO" and testing:
                return self._reply(jn, "busy")
            cur = self.codo if jn == "CODO" else self.cart
            dest = cur + v if rel else v
            clipped = False
            if self.ref and not lo <= dest <= hi:
                dest, clipped = min(max(dest, lo), hi), True
            if jn == "CODO":
                self.codo_obj, self._codo_moving, self.codo_run = dest, True, 0.0
            else:
                self.cart_obj, self._cart_moving, self.cart_run = dest, True, 0.0
            self._reply(jn, "clipped" if clipped else "ok")
        elif c == "RUN":
            jn = {"CARRO": "CARRITO"}.get(t[1], t[1]) if len(t) > 1 else ""
            v = num(2)
            if jn not in ("CODO", "CARRITO") or v is None:
                self._say("ERR RUN uso: RUN <CARRITO|BASE|HOMBRO|CODO> <velocidad con signo> (0 = apagar)")
                return
            if jn == "CODO" and testing:
                return self._reply("RUN", "busy")
            lo, hi = self.lim[jn]
            vmin, vmax = (1.0, 90.0) if jn == "CODO" else (5.0, 150.0)
            pos = self.codo if jn == "CODO" else self.cart
            if v and self.ref and ((v > 0 and pos >= hi) or (v < 0 and pos <= lo)):
                return self._reply("RUN", "limit")
            sp = min(max(abs(v), vmin), vmax) if v else 0.0
            if jn == "CODO":
                self._codo_moving = False
                self.codo_run = math.copysign(sp, v) if v else 0.0
                self.vel_codo = sp or self.vel_codo
            else:
                self._cart_moving = False
                self.cart_run = math.copysign(sp, v) if v else 0.0
                self.vel_cart = sp or self.vel_cart
            self._reply("RUN", "clipped" if v and sp != abs(v) else "ok")
        elif c == "VEL":
            jn = t[1] if len(t) > 1 else ""
            v = num(2)
            if jn not in ("CODO", "CARRITO", "CARRO") or v is None or v <= 0:
                self._say("ERR VEL uso: VEL CODO <grados/s> | VEL CARRITO <mm/s>")
                return
            if jn == "CODO":
                self.vel_codo = min(max(v, 1.0), 90.0)
                self._reply("VEL", "clipped" if self.vel_codo != v else "ok")
            else:
                self.vel_cart = min(max(v, 5.0), 150.0)
                self._reply("VEL", "clipped" if self.vel_cart != v else "ok")
        elif c in ("TOOL", "HERRAMIENTA", "PUMP", "BOMBA"):
            arg = t[1] if len(t) > 1 else ""
            if arg not in ("0", "1", "ON", "OFF"):
                self._say(f"ERR {c} uso: {c} 0|1")
                return
            on = 1 if arg in ("1", "ON") else 0
            if c in ("TOOL", "HERRAMIENTA"):
                self.tool = on
                self._say("OK TOOL")
            else:
                self.pump = self.ventosa = on
                self._say("OK PUMP")
        elif c == "LIMIT":
            jn = {"CARRO": "CARRITO"}.get(t[1], t[1]) if len(t) > 1 else ""
            lo, hi = num(2), num(3)
            if jn not in self.lim or lo is None or hi is None or not lo < hi:
                self._say("ERR LIMIT uso: LIMIT <CARRITO|BASE|HOMBRO|CODO> <min> <max>")
                return
            self.lim[jn] = (lo, hi)
            if jn in self.J:
                self.J[jn].lim = [lo, hi]
            self._say("OK LIMIT")
        elif c == "LIMITS":
            L = self.lim
            self._say("LIMITS " + " ".join(
                f"{k.lower()}={L[k][0]:.1f}..{L[k][1]:.1f}" for k in ("CARRITO", "BASE", "HOMBRO", "CODO")))
        # --- v4 ---------------------------------------------------------------------------------
        elif c == "POS":
            jn = t[1] if len(t) > 1 else ""
            rel = len(t) > 2 and t[2] == "REL"
            v = num(3 if rel else 2)
            if jn not in self.J or v is None:
                self._say("ERR POS uso: POS <BASE|HOMBRO> <grados> | POS <BASE|HOMBRO> REL <delta>")
                return
            lo, hi = self.lim[jn]
            if not rel and not lo <= v <= hi:
                self._say(f"ERR {jn} fuera_de_limite {lo:.1f}..{hi:.1f}")
                return
            if not rel and not self.ref:
                return self._reply("POS", "no_ref")
            if testing:
                return self._reply("POS", "busy")
            j = self.J[jn]
            self._read(j)
            base = j.target if j.mode == "pos" else j.deg
            goal = base + v if rel else v
            res = "ok"
            if self.ref and not lo <= goal <= hi:
                goal, res = min(max(goal, lo), hi), "clipped"
            self._pos_begin(j)
            j.target, j.mode = goal, "pos"
            self._reply("POS", res)
        elif c == "PID":
            jn = t[1] if len(t) > 1 else ""
            kp, ki, kd = num(2), num(3), num(4)
            if jn not in self.J or None in (kp, ki, kd) or min(kp, ki, kd) < 0:
                self._say("ERR PID uso: PID <BASE|HOMBRO> <kp> <ki> <kd>")
                return
            self.J[jn].P.update({"KP": kp, "KI": ki, "KD": kd})
            self._say("OK PID")
        elif c == "PARAM":
            jn = {"CARRO": "CARRITO"}.get(t[1], t[1]) if len(t) > 1 else ""
            name = t[2] if len(t) > 2 else ""
            v = num(3)
            if jn not in ("BASE", "HOMBRO", "CODO", "CARRITO") or name not in PARAM_NAMES or v is None:
                self._say("ERR PARAM uso: PARAM <junta> <NOMBRE> <valor>")
                return
            r = self._param(jn, name, v)
            if r in ("ok", "clipped"):
                self._say(f"OK PARAM {jn} {name} {v:g}" + (" recortado" if r == "clipped" else ""))
            else:
                self._say(f"ERR PARAM {jn} {name} {r}")
        elif c == "PARAMSAVE":
            self._say("OK PARAMSAVE")
        elif c == "TEST":
            jn = t[1] if len(t) > 1 else ""
            typ = t[2] if len(t) > 2 else ""
            args = [num(3 + i, 0.0) for i in range(4)]
            if jn not in self.J or typ not in TEST_NAMES[1:] or any(
                    len(t) > 3 + i and num(3 + i) is None for i in range(4)):
                self._say("ERR TEST uso: TEST <BASE|HOMBRO> <DIR|RAMP|VELMAP|STEP|CPR|PID_STEP> [a] [b] [c] [d]")
                return
            self._reply("TEST", self._test_start(jn, typ, *args))
        elif c == "TESTABORT":
            if testing:
                self._test_end("aborted", "user")
            self._say("OK TESTABORT")
        elif c == "MARK":
            if testing:
                self.T["mark_pending"] = True
                self.T["marks"] = min(255, self.T["marks"] + 1)
                self._say("OK MARK")
            else:
                self._say("ERR MARK busy")
        elif c == "TESTDATA":
            self._testdata(int(num(1, -1)), int(num(2, -1)))
        elif c == "SEEK":
            jn = {"CARRO": "CARRITO"}.get(t[1], t[1]) if len(t) > 1 else ""
            v, mx = num(2), num(3, 0.0)
            if jn not in ("CODO", "CARRITO") or not v or mx is None:
                self._say("ERR SEEK uso: SEEK <CODO|CARRITO> <velocidad con signo> [maximo]")
                return
            if jn == "CODO" and testing:
                return self._reply("SEEK", "busy")
            start = self.codo if jn == "CODO" else self.cart
            self.seek[jn] = (v, start, mx or (360.0 if jn == "CODO" else 1800.0))
            if jn == "CODO":
                self._codo_moving, self.codo_run = False, 0.0
            else:
                self._cart_moving, self.cart_run = False, 0.0
            self._say("OK SEEK")
        else:
            self._say(f"ERR {c} desconocido (HELP para la lista)")

    def _param(self, jn: str, name: str, v: float) -> str:
        if jn == "CARRITO":
            if name != "MM_PER_REV" or v <= 0:
                return "bad_arg"
            self.mm_per_rev = v
            return "ok"
        if jn == "CODO":
            if name != "GEAR" or v <= 0:
                return "bad_arg"
            self.codo_gear = v
            return "ok"
        if name == "MM_PER_REV":
            return "bad_arg"
        j = self.J[jn]
        res = "ok"
        if name in ("CPR", "GEAR") and v <= 0:
            return "bad_arg"
        if name in ("ENC_SIGN", "MOTOR_SIGN") and v not in (1.0, -1.0):
            return "bad_arg"
        if name in ("U_MAX", "TEST_UCAP", "STALL_U", "DEADBAND", "GRAV") and not 0 <= v <= 100:
            v, res = min(max(v, 0.0), 100.0), "clipped"
        if name in ("HOLD_LINK", "FC_STOP"):
            v = 1.0 if v else 0.0
        if name in ("KP", "KI", "KD", "TOL", "VMAX", "ACCEL", "SLEW", "SETTLE_MS", "KFF_V", "KFF_A") and v < 0:
            return "bad_arg"
        j.P[name] = v
        if name in ("CPR", "GEAR", "ENC_SIGN", "MOTOR_SIGN"):
            if self.T["state"] == "running" and self.T["joint"] == jn:
                self._test_end("aborted", "user")
            if j.mode == "pos":
                self._set_idle(j)
            self._read(j)
        return res

    def _testdata(self, frm: int, to: int) -> None:
        T = self.T
        if T["state"] == "running":
            return self._say("ERR TESTDATA busy")
        if not self.buf:
            return self._say("ERR TESTDATA sin_datos")
        parts = (len(self.buf) + CHUNK - 1) // CHUNK
        frm = max(frm, 0)
        to = parts - 1 if to < 0 or to >= parts else to
        for i in range(frm, to + 1):
            for half in (0, 16):
                a = i * CHUNK + half
                s = self.buf[a:min(a + 16, (i + 1) * CHUNK)]
                if not s:
                    break
                self._say(f"TD {a} {len(s)} " + " ".join(f"{int(round(u * 100))},{c},{f}" for u, c, f in s))
        self._say(f"TDEND id={T['id']} junta={self.J[T['joint']].name} tipo={T['type']} dt={T['dt']} "
                  f"n={len(self.buf)} partes={parts} fallas=0")

    # --- estado -----------------------------------------------------------------------------------
    def _fc(self) -> dict:
        return {
            "base": int(self.J["BASE"].fc()),
            "hombro": int(self.J["HOMBRO"].fc()),
            "codo": int(abs(self.codo) >= 118.0),
            "c1": int(self.cart <= 0.5 and self.ref),
            "c2": int(self.cart >= 1199.5),
            "ventosa": self.ventosa,
        }

    def _status(self) -> None:
        fc = self._fc()
        b, h = self.J["BASE"], self.J["HOMBRO"]
        codo_spd = 200.0 * self.codo_gear / 360.0
        cart_spm = 200.0 / self.mm_per_rev
        self._say(
            f"ST main=1 aux=1 ref_main={int(self.ref)} ref_aux={int(self.ref)} "
            f"base={b.deg:.2f} hombro={h.deg:.2f} codo={self.codo:.2f} codo_obj={self.codo_obj:.2f} "
            f"carrito={self.cart:.2f} carrito_obj={self.cart_obj:.2f} "
            f"pwm_base={round(b.u)} pwm_hombro={round(h.u)} "
            f"mov_base={int(b.u != 0)} mov_hombro={int(h.u != 0)} "
            f"mov_codo={int(self._codo_moving or self.codo_run != 0 or self.seek['CODO'] is not None)} "
            f"mov_carrito={int(self._cart_moving or self.cart_run != 0 or self.seek['CARRITO'] is not None)} "
            f"tool={self.tool} pump={self.pump} fc_base={fc['base']} fc_hombro={fc['hombro']} "
            f"fc_codo={fc['codo']} fc_c1={fc['c1']} fc_c2={fc['c2']} fc_ventosa={fc['ventosa']}")
        T = self.T
        self._say(
            f"SX cnt_base={b.counts} cnt_hombro={h.counts} u_base={b.u:.2f} u_hombro={h.u:.2f} "
            f"ref_base={b.ref:.3f} ref_hombro={h.ref:.3f} obj_base={b.target:.3f} obj_hombro={h.target:.3f} "
            f"modo_base={b.mode} modo_hombro={h.mode} test={T['state']} test_tipo={T['type']} "
            f"test_junta={self.J[T['joint']].name} test_id={T['id']} test_n={T['n']} "
            f"test_marcas={T['marks']} test_motivo={T['reason']} test_dt={T['dt']} "
            f"pasos_codo={round(self.codo * codo_spd)} seek_codo={self.seek_steps['CODO']} "
            f"pasos_carrito={round(self.cart * cart_spm)} seek_carrito={self.seek_steps['CARRITO']}")

    # --- bucle ------------------------------------------------------------------------------------
    def _steppers(self, dt: float) -> None:
        if self._codo_moving:
            step = self.vel_codo * dt
            d = self.codo_obj - self.codo
            if abs(d) <= step:
                self.codo, self._codo_moving = self.codo_obj, False
                self._ev("MAIN", "elbow_done")
            else:
                self.codo += math.copysign(step, d)
        if self._cart_moving:
            step = self.vel_cart * dt
            d = self.cart_obj - self.cart
            if abs(d) <= step:
                self.cart, self._cart_moving = self.cart_obj, False
                self._ev("AUX", "done")
            else:
                self.cart += math.copysign(step, d)
        for name in ("CODO", "CARRITO"):
            v = self.codo_run if name == "CODO" else self.cart_run
            if not v:
                continue
            pos = (self.codo if name == "CODO" else self.cart) + v * dt
            lo, hi = self.lim[name]
            hit = self.ref and (pos >= hi or pos <= lo)
            if hit:
                pos = min(max(pos, lo), hi)
            if name == "CODO":
                self.codo = self.codo_obj = pos
                if hit:
                    self.codo_run = 0.0
                    self._ev("MAIN", "limit_elbow")
            else:
                self.cart = self.cart_obj = pos
                if hit:
                    self.cart_run = 0.0
                    self._ev("AUX", "soft_limit")
        # SEEK: hasta el FC del sentido de giro
        for name, sk in list(self.seek.items()):
            if sk is None:
                continue
            v, start, mx = sk
            node = "MAIN" if name == "CODO" else "AUX"
            if name == "CODO":
                self.codo += v * dt
                pos, fc = self.codo, abs(self.codo) >= 118.0
                spu = 200.0 * self.codo_gear / 360.0
            else:
                self.cart += v * dt
                pos = self.cart
                fc = (v > 0 and self.cart >= 1199.5) or (v < 0 and self.cart <= 0.5 and self.ref) or (
                    v < 0 and self.cart <= -0.5)
                spu = 200.0 / self.mm_per_rev
            if fc:
                self.seek[name] = None
                self.seek_steps[name] = round(pos * spu)
                if name == "CODO":
                    self.codo_obj = self.codo
                else:
                    self.cart_obj = self.cart
                self._ev(node, "seek_done")
            elif abs(pos - start) >= mx:
                self.seek[name] = None
                self._ev(node, "seek_fail")

    def _run(self) -> None:
        last_st = 0.0
        last = time.monotonic()
        acc = 0.0
        while self._alive:
            time.sleep(0.02)
            now = time.monotonic()
            acc += now - last
            last = now
            with self._lock:
                if self.wd_ms and not self._wd_tripped and now - self._last_line > self.wd_ms / 1000:
                    self._wd_tripped = True
                    self._stop_all()
                    self._say("EV HOST pc_timeout")
                # Lazo de control a 8 ms (se recuperan los ciclos atrasados)
                n = 0
                while acc >= DT and n < 50:
                    self._ctrl_tick()
                    acc -= DT
                    n += 1
                acc = min(acc, DT)
                self._steppers(n * DT)
                fc = self._fc()
                main = {k: fc[k] for k in ("base", "hombro", "codo")}
                aux = {k: fc[k] for k in ("c1", "c2", "ventosa")}
                if main != self._fc_prev.get("MAIN"):
                    self._fc_prev["MAIN"] = main
                    self._say("FC MAIN " + " ".join(f"{k}={v}" for k, v in main.items()))
                if aux != self._fc_prev.get("AUX"):
                    self._fc_prev["AUX"] = aux
                    self._say("FC AUX " + " ".join(f"{k}={v}" for k, v in aux.items()))
                if self.stream_hz and now - last_st >= 1.0 / self.stream_hz:
                    last_st = now
                    self._status()
