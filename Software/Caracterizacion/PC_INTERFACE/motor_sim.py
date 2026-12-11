"""Motor simulado (puerto "SIM").

Responde con los mismos comandos y lineas que el firmware (../main/cmd.c) y reproduce la logica de
../main/motor_test.c: modos IDLE / TEST / POS / VEL, pruebas STEP / RAMP / CPR / PID_STEP / VEL_STEP, PID de
posicion con perfil y prealimentacion, PI de velocidad, corte por recorrido y bloqueo, y la descarga
TESTDATA -> TD / TDEND.

La rueda se simula con un modelo de primer orden con zona muerta y encoder cuantizado (1980 cuentas
por vuelta, contando al reves como el rover). Asi se puede probar la interfaz, las pruebas y la
identificacion sin el rover: motor_ident.py deberia recuperar aproximadamente PLANT["K"] y ["tau"].
"""

from __future__ import annotations

import math
import queue
import threading
import time

DT = 0.008               # Tm del firmware (CTRL_PERIOD_MS)
PRE_MS, POST_MS, BRAKE_MS = 500, 1000, 300
VEL_STOP = 5.0
VEL_MAX = 5000.0
STALL_MS = 1000
BUF_SAMPLES = 8000
CPR_DT_MS = 40
PART = 32
LINE = 8

TEST_NAMES = ["NONE", "STEP", "RAMP", "CPR", "PID_STEP", "VEL_STEP"]

# Mismos valores y rangos que params.c / app_config.h
PARAMS = {
    "CPR": (1980.0, 1.0, 1e7), "GEAR": (1.0, 0.001, 1000.0), "ENC_SIGN": (-1.0, -1.0, 1.0),
    "MOTOR_SIGN": (1.0, -1.0, 1.0), "KP": (0.5, 0.0, 1000.0), "KI": (0.0, 0.0, 1000.0),
    "KD": (0.01, 0.0, 1000.0), "U_MAX": (60.0, 0.0, 100.0), "DEADBAND": (0.0, 0.0, 50.0),
    "TOL": (2.0, 0.0, 360.0), "VMAX": (360.0, 0.0, 1e5), "ACCEL": (1500.0, 0.0, 1e6),
    "TEST_UCAP": (60.0, 0.0, 100.0), "SLEW": (200.0, 0.0, 1e5), "SETTLE_MS": (300.0, 0.0, 60000.0),
    "STALL_U": (30.0, 0.0, 100.0), "KFF_V": (0.0, 0.0, 100.0), "KFF_A": (0.0, 0.0, 100.0),
    "VKP": (0.05, 0.0, 100.0), "VKI": (0.5, 0.0, 1000.0), "VACC": (0.0, 0.0, 1e6), "VEL_N": (5.0, 1.0, 25.0),
}


def motor_defaults() -> dict:
    return {k: v[0] for k, v in PARAMS.items()}


# Planta "real": K [grados de rueda/s por %], tau [s], zona muerta [%], cuentas por vuelta.
# Motor de 12 V ~120 rpm en vacio (720 grados/s a 100 %)
PLANT = {"K": 7.2, "tau": 0.045, "dead": 9.0, "cpr": 1980.0, "enc_dir": -1}


def sgn(v: float) -> float:
    return 1.0 if v > 0 else (-1.0 if v < 0 else 0.0)


class Plant:
    def __init__(self) -> None:
        p = PLANT
        self.K, self.tau, self.dead, self.cpr, self.enc_dir = p["K"], p["tau"], p["dead"], p["cpr"], p["enc_dir"]
        self.theta = 0.0
        self.omega = 0.0
        self.offset = 0

    def step(self, u: float, coast: bool, dt: float) -> None:
        if u == 0.0 and not coast:
            target, tau = 0.0, 0.010            # Freno del DRV8873: se detiene rapido
        elif u == 0.0:
            target, tau = 0.0, 0.25             # Rueda libre: frena solo por friccion
        else:
            target = 0.0 if abs(u) < self.dead else self.K * (u - sgn(u) * self.dead)
            tau = self.tau
        self.omega = target + (self.omega - target) * math.exp(-dt / tau)
        self.theta += self.omega * dt

    def raw_counts(self) -> int:
        return int(round(self.enc_dir * self.theta * self.cpr / 360.0)) - self.offset


class PID:
    """Igual que ../main/pid.c (Euler hacia atras, anti-windup)."""

    def __init__(self):
        self.reset()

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


class SimMotor:
    def __init__(self) -> None:
        self._out: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._alive = True
        self.plant = Plant()
        self.P = motor_defaults()
        self.mode = "idle"
        self.u = 0.0
        self.coast = False
        self.counts = 0
        self.deg = 0.0
        self.vel = 0.0
        self.vel_hist: list[int] = []
        self.pid = PID()
        self.vpid = PID()
        self.vtarget = self.vref_v = 0.0
        self.vramp = True
        self.target = self.ref = self.vref = self.aref = 0.0
        self.settle_ms = 0
        self.done_sent = False
        self.stall_counts = 0
        self.stall_ms = 0
        self.stream_hz = 0
        self.wd_ms = 0
        self._last_line = time.monotonic()
        self._wd_tripped = False
        self.T = {"state": "idle", "type": "NONE", "id": 0, "reason": "none", "n": 0, "dt": 8, "marks": 0}
        self.buf: list[tuple[float, int, int]] = []
        self._say("# Caracterizacion lista: motor SIMULADO. HELP para ver los comandos")
        threading.Thread(target=self._run, daemon=True).start()

    # --- interfaz tipo serial.Serial --------------------------------------------------------------
    def write(self, data: bytes) -> int:
        for line in data.decode(errors="replace").splitlines():
            with self._lock:
                self._last_line = time.monotonic()
                self._wd_tripped = False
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

    # =============================================================================================
    # Logica de motor_test.c
    # =============================================================================================
    def _to_deg(self, c: float) -> float:
        return c * 360.0 / (self.P["CPR"] * self.P["GEAR"])

    def _read(self) -> None:
        self.counts = int(self.P["ENC_SIGN"] * self.plant.raw_counts())
        self.deg = self._to_deg(self.counts)

    def _set_idle(self) -> None:
        self.mode, self.u, self.coast = "idle", 0.0, False
        self.vtarget = self.vref_v = 0.0

    # --- control de velocidad (vel_step de motor_test.c) ------------------------------------------
    def _vel_begin(self) -> None:
        if self.mode != "vel":
            self.vref_v = self.vel
            self.vpid.reset()
        self.stall_ms, self.stall_counts = 0, self.counts

    def _vel_step(self) -> bool:
        P = self.P
        acc = P["VACC"]
        if not self.vramp or acc <= 0:
            self.vref_v = self.vtarget
        else:
            dv, d = acc * DT, self.vtarget - self.vref_v
            self.vref_v = self.vtarget if abs(d) <= dv else self.vref_v + sgn(d) * dv
        self.coast = False
        if self.vtarget == 0 and self.vref_v == 0 and abs(self.vel) < VEL_STOP:
            self.u = 0.0
            self.vpid.reset()
            return False
        umax, db = P["U_MAX"], P["DEADBAND"]
        ff = P["KFF_V"] * self.vref_v + (sgn(self.vref_v) * db if self.vref_v != 0 and db > 0 else 0.0)
        ff = min(max(ff, -umax), umax)
        u = self.vpid.update(P["VKP"], P["VKI"], 0.0, -umax - ff, umax - ff, self.vref_v, self.vel, DT)
        self.u = min(max(u + ff, -umax), umax)
        return self._stalled()

    def _slew(self, u: float, target: float) -> float:
        rate = self.P["SLEW"]
        if target == 0.0 or rate <= 0.0:
            return target
        if sgn(u) != sgn(target) and u != 0.0:
            return 0.0
        if abs(target) <= abs(u):
            return target
        step = rate * DT
        return target if abs(target - u) <= step else u + sgn(target) * step

    def _stalled(self) -> bool:
        if abs(self.u) < self.P["STALL_U"] or self.P["STALL_U"] <= 0:
            self.stall_ms, self.stall_counts = 0, self.counts
            return False
        if abs(self.counts - self.stall_counts) > 2:
            self.stall_counts, self.stall_ms = self.counts, 0
            return False
        self.stall_ms += 8
        return self.stall_ms >= STALL_MS

    def _pos_begin(self) -> None:
        if self.mode != "pos":
            self.ref, self.vref, self.aref = self.deg, 0.0, 0.0
            self.pid.reset()
        self.settle_ms, self.done_sent = 0, False
        self.stall_ms, self.stall_counts = 0, self.counts

    def _profile(self) -> None:
        v0 = self.vref
        vmax, acc = self.P["VMAX"], self.P["ACCEL"]
        dist = self.target - self.ref
        if vmax <= 0 or dist == 0:
            self.ref, self.vref = self.target, 0.0
        else:
            d = sgn(dist)
            if acc > 0:
                v_des = d * min(vmax, math.sqrt(2 * acc * abs(dist)))
                dv = acc * DT
                self.vref = v_des if abs(v_des - self.vref) <= dv else self.vref + sgn(v_des - self.vref) * dv
            else:
                self.vref = d * vmax
            step = self.vref * DT
            if sgn(self.vref) == d and abs(step) >= abs(dist):
                self.ref, self.vref = self.target, 0.0
            else:
                self.ref += step
        self.aref = min(max((self.vref - v0) / DT, -acc), acc) if acc > 0 and self.vref != 0 else 0.0

    def _pid_out(self) -> float:
        P = self.P
        umax, db = P["U_MAX"], P["DEADBAND"]
        ff_fric = self.vref != 0 and P["KFF_V"] > 0
        ff = P["KFF_V"] * self.vref + P["KFF_A"] * self.aref
        if ff_fric:
            ff += sgn(self.vref) * db
        ff = min(max(ff, -umax), umax)
        u = self.pid.update(P["KP"], P["KI"], P["KD"], -umax - ff, umax - ff, self.ref, self.deg, DT)
        if not ff_fric and db > 0 and u != 0 and abs(self.ref - self.deg) > P["TOL"]:
            u += sgn(u) * db
        return min(max(u + ff, -umax), umax)

    def _pos_step(self, report: bool) -> bool:
        self._profile()
        self.u = self._pid_out()
        self.coast = False
        if self._stalled():
            return True
        if report:
            if self.ref == self.target and abs(self.target - self.deg) <= self.P["TOL"]:
                self.settle_ms += 8
                if not self.done_sent and self.settle_ms >= self.P["SETTLE_MS"]:
                    self.done_sent = True
                    self._say("EV MCU done")
            else:
                self.settle_ms = 0
        return False

    def _test_end(self, state: str, reason: str) -> None:
        T = self.T
        T["state"], T["reason"] = state, reason
        if T["type"] == "PID_STEP" and state == "done":
            self.mode, self.done_sent = "pos", True
        else:
            self._set_idle()
        self._say("EV MCU " + ("test_done" if state == "done" else "test_aborted"))

    def _test_u(self, t: int):
        T = self.T
        a, b, d = T["a"], T["b"], T["d"]
        if T["type"] == "STEP":
            if t < PRE_MS:
                return 0.0, False, False
            if t < PRE_MS + b:
                return a, False, False
            return 0.0, t >= PRE_MS + b + POST_MS, d != 0
        if T["type"] == "RAMP":
            n = math.ceil(a)
            k = int(t // b)
            if k >= 4 * n:
                return 0.0, t >= 4 * n * b + BRAKE_MS, False
            seg, i = k // n, k % n
            lvl = min(float(i + 1) if seg in (0, 2) else float(n - 1 - i), a)
            return (lvl if seg < 2 else -lvl), False, False
        if T["type"] == "CPR":
            if t >= b * 1000:
                return 0.0, True, False
            return a, False, False
        return 0.0, True, False

    def _test_log(self) -> None:
        T = self.T
        if T["t"] < T["next"]:
            return
        T["next"] += T["dt"]
        if len(self.buf) >= BUF_SAMPLES:
            self._test_end("done", "full")
            return
        flags = (1 if T["mark_pending"] else 0) | (4 if T["step_on"] else 0)
        T["mark_pending"] = False
        ref = self.ref if T["type"] == "PID_STEP" else (self.vref_v if T["type"] == "VEL_STEP" else 0.0)
        self.buf.append((round(max(-100.0, min(100.0, self.u)), 2), self.counts, flags, round(ref, 2)))
        T["n"] = len(self.buf)

    def _test_step(self) -> None:
        T = self.T
        t = T["t"]
        if T["type"] not in ("PID_STEP", "VEL_STEP") and abs(self.deg - T["start"]) > T["c"]:
            return self._test_end("done", "travel")
        check_stall = True
        if T["type"] == "RAMP":   # Igual que el firmware: el bloqueo cuenta recien cuando arranco en ese sentido
            seg = int(t // T["b"]) // math.ceil(T["a"])   # 0 sube +, 1 baja +, 2 sube -, 3 baja -
            half = 1 if seg >= 2 else 0
            if half != T.get("ramp_half", 0):
                T["ramp_half"], T["ramp_moved"], T["ramp_cnt0"] = half, False, self.counts
            if not T.get("ramp_moved") and abs(self.counts - T.get("ramp_cnt0", self.counts)) > 20:
                T["ramp_moved"] = True
            check_stall = T.get("ramp_moved", False) and seg in (0, 2)
        if not check_stall:
            self.stall_ms, self.stall_counts = 0, self.counts
        elif self._stalled():
            return self._test_end("aborted", "stall")
        if T["type"] == "CPR" and T["d"] > 0 and T["marks"] >= T["d"] and not T["mark_pending"]:
            return self._test_end("done", "marks")
        if T["type"] == "PID_STEP":
            if not T["step_on"] and t >= PRE_MS:
                T["step_on"] = True
                self.target = T["start"] + T["a"]
                if T["c"] == 0:
                    self.ref, self.vref = self.target, 0.0
            if t >= PRE_MS + T["b"]:
                return self._test_end("done", "none")
            if self._pos_step(False):
                return self._test_end("aborted", "stall")
        elif T["type"] == "VEL_STEP":
            if not T["step_on"] and t >= PRE_MS:
                T["step_on"] = True
                self.vtarget = T["a"]
            if t >= PRE_MS + T["b"]:
                self.vtarget = 0.0
            if t >= PRE_MS + T["b"] + POST_MS:
                return self._test_end("done", "none")
            if self._vel_step():
                return self._test_end("aborted", "stall")
        else:
            ut, end, coast = self._test_u(t)
            if end:
                return self._test_end("done", "none")
            self.u = ut if T["type"] == "STEP" else self._slew(self.u, ut)
            self.coast = coast
        self._test_log()
        T["t"] += 8

    def _ctrl_tick(self) -> None:
        self._read()
        self.vel_hist.append(self.counts)
        if len(self.vel_hist) > 26:
            self.vel_hist.pop(0)
        n = min(int(self.P["VEL_N"]), len(self.vel_hist) - 1)
        self.vel = self._to_deg(self.counts - self.vel_hist[-1 - n]) / (DT * n) if n > 0 else 0.0
        if self.mode == "test":
            if self.T["state"] == "running":
                self._test_step()
            else:
                self._set_idle()
        elif self.mode == "pos":
            if self._pos_step(True):
                self._set_idle()
                self._say("EV MCU fault")
        elif self.mode == "vel":
            if self._vel_step():
                self._set_idle()
                self._say("EV MCU fault")
        self.plant.step(self.P["MOTOR_SIGN"] * self.u, self.coast, DT)

    # =============================================================================================
    # Comandos (cmd.c)
    # =============================================================================================
    def _test_start(self, typ: str, a: float, b: float, c: float, d: float) -> str:
        T = self.T
        if T["state"] == "running":
            return "ERR TEST busy"
        res = "OK TEST"
        cap = self.P["TEST_UCAP"]
        if typ == "STEP":
            a = a or cap / 2
            b = b if b > 0 else 1000.0
            c = c if c > 0 else 3600.0
        elif typ == "RAMP":
            a = abs(a or cap)
            b = b if b > 0 else 100.0
            c = c if c > 0 else 360000.0
        elif typ == "CPR":
            a = a or 20.0
            b = b if b > 0 else 60.0
            c = c if c > 0 else 36000.0
        elif typ == "PID_STEP":
            if a == 0 or abs(a) > 3600:
                return "ERR TEST bad_arg"
            b = b if b > 0 else 3000.0
        elif typ == "VEL_STEP":
            if a == 0:
                return "ERR TEST bad_arg"
            if abs(a) > VEL_MAX:
                a, res = math.copysign(VEL_MAX, a), "OK TEST recortado"
            b = b if b > 0 else 2000.0
        if typ not in ("PID_STEP", "VEL_STEP") and abs(a) > cap:
            a = math.copysign(cap, a)
            res = "OK TEST recortado"
        max_ms = BUF_SAMPLES * (CPR_DT_MS if typ == "CPR" else 8)
        if typ == "CPR" and b * 1000 > max_ms:
            b, res = max_ms / 1000, "OK TEST recortado"
        elif typ == "RAMP":
            steps = 4 * math.ceil(a)
            if steps * b + BRAKE_MS > max_ms:
                b, res = math.floor((max_ms - BRAKE_MS) / steps), "OK TEST recortado"
        elif typ != "CPR" and PRE_MS + b + POST_MS > max_ms:
            b, res = max_ms - PRE_MS - POST_MS, "OK TEST recortado"
        self._read()
        if typ == "PID_STEP":
            self._pos_begin()
            self.ref = self.target = self.deg
            self.vref = 0.0
        elif typ == "VEL_STEP":
            self._vel_begin()
            self.vtarget = 0.0
            self.vramp = c != 0
        else:
            self.u = 0.0
        self.mode = "test"
        self.stall_ms, self.stall_counts = 0, self.counts
        self.buf = []
        T.update({"state": "running", "type": typ, "id": (T["id"] + 1) % 256, "reason": "none",
                  "a": a, "b": b, "c": c, "d": d, "t": 0, "n": 0,
                  "dt": CPR_DT_MS if typ == "CPR" else 8, "next": 0, "marks": 0,
                  "mark_pending": False, "start": self.deg, "step_on": False,
                  "ramp_half": 0, "ramp_moved": False, "ramp_cnt0": self.counts})
        return res

    def _status(self) -> None:
        T = self.T
        self._say(f"ST cnt={self.counts} deg={self.deg:.3f} vel={self.vel:.1f} u={self.u:.2f} "
                  f"ref={self.ref:.3f} obj={self.target:.3f} vref={self.vref_v:.1f} vobj={self.vtarget:.1f} modo={self.mode} test={T['state']} "
                  f"test_tipo={T['type']} test_id={T['id']} test_n={T['n']} test_marcas={T['marks']} "
                  f"test_motivo={T['reason']} test_dt={T['dt']}")

    def _testdata(self, frm: int, to: int) -> None:
        T = self.T
        if T["state"] == "running":
            return self._say("ERR TESTDATA busy")
        n = len(self.buf)
        if n == 0:
            return self._say("ERR TESTDATA sin_datos")
        parts = (n + PART - 1) // PART
        frm = max(frm, 0)
        to = parts - 1 if to < 0 or to >= parts else to
        for first in range(frm * PART, min((to + 1) * PART, n), LINE):
            chunk = self.buf[first:first + LINE]
            self._say(f"TD {first} {len(chunk)} " + " ".join(f"{round(u * 100)},{c},{f},{round(r * 100)}" for u, c, f, r in chunk))
        self._say(f"TDEND id={T['id']} junta=motor tipo={T['type']} dt={T['dt']} n={n} partes={parts} fallas=0")

    def _cmd(self, line: str) -> None:
        tok = line.strip().split()
        if not tok:
            return
        c = tok[0].upper()

        def num(i, default=None):
            try:
                return float(tok[i].replace(",", "."))
            except (IndexError, ValueError):
                return default

        if c == "PING":
            return
        if c == "HELP":
            self._say("# Motor SIMULADO: TEST <STEP|RAMP|CPR|PID_STEP|VEL_STEP> a b c d, VEL <grados/s>, TESTABORT, MARK, TESTDATA, "
                      "PARAM <N> <v>, PARAMS, PARAMSAVE, STOP, ZERO, STATUS, STREAM <hz>, WATCHDOG <ms>")
        elif c == "STATUS":
            self._status()
        elif c == "STREAM":
            hz = num(1)
            if hz is None or hz < 0:
                return self._say("ERR STREAM bad_arg")
            self.stream_hz = min(hz, 50)
            self._say("OK STREAM")
        elif c == "WATCHDOG":
            ms = num(1)
            if ms is None or (ms != 0 and not 200 <= ms <= 60000):
                return self._say("ERR WATCHDOG bad_arg")
            self.wd_ms = ms
            self._say("OK WATCHDOG")
        elif c == "STOP":
            if self.T["state"] == "running":
                self._test_end("aborted", "stop")
            self._set_idle()
            self._say("OK STOP")
        elif c == "VEL":
            v = num(1)
            if v is None:
                return self._say("ERR VEL bad_arg")
            if self.T["state"] == "running":
                return self._say("ERR VEL busy")
            res = "OK VEL"
            if v == 0:
                self._set_idle()
            else:
                if abs(v) > VEL_MAX:
                    v, res = math.copysign(VEL_MAX, v), "OK VEL recortado"
                self._vel_begin()
                self.vtarget, self.vramp, self.mode = v, True, "vel"
            self._say(res)
        elif c == "ZERO":
            if self.T["state"] == "running":
                self._test_end("aborted", "stop")
            self._set_idle()
            self.plant.offset += self.plant.raw_counts()
            self._read()
            self.vel_hist = []
            self._say("OK ZERO")
        elif c == "PARAM":
            name = tok[1].upper() if len(tok) > 1 else ""
            v = num(2)
            if name not in PARAMS or v is None or not PARAMS[name][1] <= v <= PARAMS[name][2] or (
                    name in ("ENC_SIGN", "MOTOR_SIGN") and v == 0):
                return self._say("ERR PARAM bad_arg")
            if name in ("ENC_SIGN", "MOTOR_SIGN"):
                v = 1.0 if v > 0 else -1.0
            self.P[name] = v
            if name in ("CPR", "GEAR", "ENC_SIGN", "MOTOR_SIGN"):
                if self.T["state"] == "running":
                    self._test_end("aborted", "user")
                if self.mode in ("pos", "vel"):
                    self._set_idle()
                self._read()
            self._say(f"OK PARAM {name} {v:g}")
        elif c == "PARAMS":
            self._say("PRM " + " ".join(f"{k}={v:g}" for k, v in self.P.items()))
        elif c == "PARAMSAVE":
            self._say("OK PARAMSAVE")
        elif c == "TEST":
            typ = tok[1].upper() if len(tok) > 1 else ""
            args = [num(i, None) for i in range(2, 6)]
            if typ not in TEST_NAMES[1:] or any(a is None for a in args[:len(tok) - 2]):
                return self._say("ERR TEST bad_arg")
            self._say(self._test_start(typ, *[a or 0.0 for a in args]))
        elif c == "TESTABORT":
            if self.T["state"] == "running":
                self._test_end("aborted", "user")
            self._say("OK TESTABORT")
        elif c == "MARK":
            if self.T["state"] != "running":
                return self._say("ERR MARK busy")
            self.T["mark_pending"] = True
            self.T["marks"] = min(255, self.T["marks"] + 1)
            self._say("OK MARK")
        elif c == "TESTDATA":
            self._testdata(int(num(1, -1)), int(num(2, -1)))
        else:
            self._say(f"ERR {c} desconocido")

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
                    if self.T["state"] == "running":
                        self._test_end("aborted", "pc")
                    self._set_idle()
                    self._say("EV MCU pc_timeout")
                n = 0
                while acc >= DT and n < 50:   # Lazo de control a 8 ms (recupera los ciclos atrasados)
                    self._ctrl_tick()
                    acc -= DT
                    n += 1
                acc = min(acc, DT)
                if self.stream_hz and now - last_st >= 1.0 / self.stream_hz:
                    last_st = now
                    self._status()
