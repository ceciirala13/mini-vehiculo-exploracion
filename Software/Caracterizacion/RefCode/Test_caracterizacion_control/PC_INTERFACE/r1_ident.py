"""Analisis de las pruebas de caracterizacion y diseno del PID (reemplaza MATLAB/Simulink del informe).

Cada prueba descargada se guarda en runs/*.csv:
    # junta=base
    # tipo=STEP
    # dt_ms=8
    # cpr=35640
    # gear=1
    # args=30 1500 0 0
    t_s,u_pct,counts,deg,flags

Modelo (como el informe, seccion 5): velocidad de la junta de primer orden con zona muerta
    w_ss = K * (u - sign(u) * u0)         [grados/s],  u en % de PWM
    G_v(s) = K / (tau s + 1),   G_pos(s) = K / (s (tau s + 1))
El PID es el mismo de MAIN_MCU/components/pid (Euler hacia atras, anti-windup) a Tm = 8 ms, con la
compensacion de zona muerta y la saturacion del firmware.

Uso por linea de comandos:
    python r1_ident.py runs/2026..._base_STEP.csv            # analiza e imprime el resultado
    python r1_ident.py --design K tau u0 [u_max]               # disena ganancias
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
from typing import Any

import numpy as np

TM = 0.008


# =================================================================================================
# Archivos
# =================================================================================================
def save_run(path: str, meta: dict, samples: list[tuple[float, int, int]]) -> None:
    """samples: [(u_pct, counts, flags)] con periodo meta['dt_ms']."""
    dt = float(meta["dt_ms"]) / 1000.0
    scale = 360.0 / (float(meta["cpr"]) * float(meta["gear"]))
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="") as f:
        for k, v in meta.items():
            f.write(f"# {k}={v}\n")
        w = csv.writer(f)
        w.writerow(["t_s", "u_pct", "counts", "deg", "flags"])
        for i, (u, c, fl) in enumerate(samples):
            w.writerow([f"{i * dt:.3f}", f"{u:.2f}", c, f"{c * scale:.4f}", fl])


def load_run(path: str) -> dict:
    meta: dict[str, Any] = {}
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                k, _, v = line[1:].strip().partition("=")
                meta[k.strip()] = v.strip()
            elif line.startswith("t_s"):
                continue
            elif line.strip():
                rows.append([float(x) for x in line.strip().split(",")])
    a = np.array(rows, dtype=float).reshape(-1, 5)
    return {
        "meta": meta,
        "t": a[:, 0],
        "u": a[:, 1],
        "counts": a[:, 2],
        "deg": a[:, 3],
        "flags": a[:, 4].astype(int),
        "dt": float(meta.get("dt_ms", 8)) / 1000.0,
        "name": os.path.basename(path),
    }


# =================================================================================================
# Utilidades
# =================================================================================================
def velocity(deg: np.ndarray, dt: float, window_s: float = 0.05) -> np.ndarray:
    """Derivada suavizada (ajuste lineal local; evita el ruido de cuantizacion del encoder)."""
    n = len(deg)
    if n < 3:
        return np.zeros(n)
    w = max(1, int(round(window_s / dt / 2)))
    try:
        from scipy.signal import savgol_filter

        win = 2 * w + 1
        if win > n:
            win = n if n % 2 else n - 1
        if win >= 3:
            return savgol_filter(deg, win, 1, deriv=1, delta=dt)
    except ImportError:
        pass
    v = np.zeros(n)
    for i in range(n):
        a, b = max(0, i - w), min(n, i + w + 1)
        if b - a >= 2:
            v[i] = np.polyfit(np.arange(a, b) * dt, deg[a:b], 1)[0]
    return v


def segments(u: np.ndarray, min_len: int = 1) -> list[tuple[int, int, float]]:
    """Tramos consecutivos con el mismo u: [(inicio, fin_exclusivo, u)]."""
    out = []
    i = 0
    n = len(u)
    while i < n:
        j = i
        while j < n and u[j] == u[i]:
            j += 1
        if j - i >= min_len:
            out.append((i, j, float(u[i])))
        i = j
    return out


def _f(v, nd=4):
    return None if v is None or not np.isfinite(v) else round(float(v), nd)


# =================================================================================================
# Analisis por prueba
# =================================================================================================
def analyze(run: dict, cur: dict | None = None) -> dict:
    """Devuelve {'tipo', 'resumen' (texto), 'resultado' (numeros), 'sugerido' (parametros),
    'series' (para graficar)}. cur: parametros vigentes de la junta (para comparar / simular)."""
    typ = run["meta"].get("tipo", "?").upper()
    fn = {
        "DIR": an_dir, "RAMP": an_ramp, "VELMAP": an_velmap, "STEP": an_step, "CPR": an_cpr,
        "PID_STEP": an_pid_step,
    }.get(typ)
    t, u, deg = run["t"], run["u"], run["deg"]
    base = {
        "tipo": typ,
        "junta": run["meta"].get("junta"),
        "series": {"t": t.round(4).tolist(), "u": u.round(3).tolist(), "deg": deg.round(4).tolist(),
                   "vel": velocity(deg, run["dt"]).round(3).tolist()},
        "resultado": {}, "sugerido": {}, "resumen": "",
    }
    if fn is None or len(t) < 3:
        base["resumen"] = "Sin analisis para esta prueba"
        return base
    fn(run, base, cur or {})
    return base


def an_dir(run, out, cur):
    u, c = run["u"], run["counts"]
    pos = u > 0
    neg = u < 0
    res = out["resultado"]
    dpos = _delta_during(c, pos)
    dneg = _delta_during(c, neg)
    res.update({"cuentas_con_u_pos": dpos, "cuentas_con_u_neg": dneg})
    moved = abs(dpos) > 10 or abs(dneg) > 10
    enc = float(cur.get("ENC_SIGN", 1))
    if not moved:
        out["resumen"] = ("El encoder casi no conto (|delta| <= 10 cuentas): u muy bajo para vencer la zona "
                          "muerta, motor sin alimentacion o encoder desconectado. Repetir con mas u.")
        return
    lines = [f"Con u > 0 el encoder conto {dpos:+d} cuentas y con u < 0 {dneg:+d}."]
    if dpos < 0 < dneg:
        out["sugerido"]["ENC_SIGN"] = -enc
        lines.append(f"El angulo baja con u positivo: cambiar ENC_SIGN a {-enc:+.0f}.")
    elif dpos > 0 > dneg:
        lines.append("ENC_SIGN correcto (u positivo hace crecer el angulo).")
    else:
        lines.append("Resultado inconsistente (mismo signo en ambos sentidos): revisar el cableado A/B.")
    lines.append("Si ademas el giro fisico con u > 0 es el contrario al deseado, cambiar MOTOR_SIGN y ENC_SIGN juntos.")
    out["resumen"] = " ".join(lines)


def _delta_during(c, mask) -> int:
    idx = np.where(mask)[0]
    if len(idx) == 0:
        return 0
    a, b = idx[0], min(idx[-1] + 25, len(c) - 1)   # Incluye la inercia despues del pulso
    return int(c[b] - c[a])


def an_ramp(run, out, cur):
    u, c, dt = run["u"], run["counts"], run["dt"]
    w = max(1, int(round(0.1 / dt)))
    moving = np.zeros(len(u), bool)
    moving[w:] = np.abs(c[w:] - c[:-w]) > 10
    # Separa subida / bajada en cada sentido
    du = np.diff(u, prepend=u[0])
    res = {}
    for sgn_name, s in (("pos", 1), ("neg", -1)):
        sel = (np.sign(u) == s)
        up = sel & (s * du >= 0)
        down = sel & (s * du < 0)
        ub = _first_u(u, moving, up)
        # Ultimo u con movimiento en la bajada
        idx = np.where(down & moving)[0]
        us = abs(float(u[idx[-1]])) if len(idx) else None
        res[f"u_arranque_{sgn_name}"] = _f(ub, 2)
        res[f"u_parada_{sgn_name}"] = _f(us, 2)
    out["resultado"] = res
    ups = [v for v in (res["u_arranque_pos"], res["u_arranque_neg"]) if v is not None]
    txt = []
    if ups:
        db = float(np.mean(ups))
        out["sugerido"]["DEADBAND"] = round(db * 0.8, 2)   # Un poco menos que el arranque (sin sobrecompensar)
        out["sugerido"]["_modelo"] = {"u0": round(db, 2)}
        txt.append(f"Arranca con u = +{res['u_arranque_pos']} % / -{res['u_arranque_neg']} %.")
        txt.append(f"Zona muerta media {db:.1f} % -> DEADBAND sugerido {db * 0.8:.1f} %.")
        if len(ups) == 2:
            asym = (res["u_arranque_pos"] - res["u_arranque_neg"]) / 2.0
            if abs(asym) > 1.0:
                txt.append(f"Asimetria {asym:+.1f} %: en el hombro es la gravedad en este angulo "
                           "(repetir RAMP en otros angulos para ajustar GRAV y GRAV_OFS).")
    else:
        txt.append("No se detecto movimiento: subir el u maximo de la rampa.")
    out["resumen"] = " ".join(txt)


def _first_u(u, moving, mask):
    idx = np.where(mask & moving)[0]
    return abs(float(u[idx[0]])) if len(idx) else None


def an_velmap(run, out, cur):
    u, deg, dt = run["u"], run["deg"], run["dt"]
    pts = []
    for a, b, uu in segments(u, min_len=int(0.3 / dt)):
        if uu == 0:
            continue
        a2 = a + (b - a) // 2   # Segunda mitad del nivel: regimen permanente
        if b - a2 < 5:
            continue
        w = np.polyfit(np.arange(a2, b) * dt, deg[a2:b], 1)[0]
        pts.append((uu, float(w)))
    out["series"]["mapa"] = pts
    res = {"puntos": [[round(a, 2), round(b, 3)] for a, b in pts]}
    txt = []
    for name, s in (("pos", 1), ("neg", -1)):
        p = [(a, b) for a, b in pts if np.sign(a) == s and abs(b) > 0.5]
        if len(p) >= 2:
            ua, wa = np.array(p).T
            K, c0 = np.polyfit(ua, wa, 1)
            u0 = -c0 / K if K else float("nan")
            res[f"K_{name}"] = _f(K)
            res[f"u0_{name}"] = _f(u0, 2)
            txt.append(f"{'+' if s > 0 else '-'}: K = {K:.4f} grados/s por %, zona muerta {u0:+.1f} %.")
    out["resultado"] = res
    Ks = [abs(res[k]) for k in ("K_pos", "K_neg") if res.get(k)]
    if Ks:
        res["K"] = _f(float(np.mean(Ks)))
        out["sugerido"]["_modelo"] = {"K": res["K"]}
        out["sugerido"]["KFF_V"] = round(1.0 / res["K"], 4)
        u0s = [abs(res[k]) for k in ("u0_pos", "u0_neg") if res.get(k) is not None]
        if u0s:
            out["sugerido"]["DEADBAND"] = round(float(np.mean(u0s)) * 0.8, 2)
            out["sugerido"]["_modelo"]["u0"] = round(float(np.mean(u0s)), 2)
    if not txt:
        txt.append("Pocos niveles con movimiento: subir u maximo o bajar el paso.")
    out["resumen"] = " ".join(txt)


def fit_step(t, deg, t_on, t_off, u, cur_db=0.0):
    """Ajuste de la posicion durante el escalon con G_pos = Kw / (s (tau s + 1)) y retardo t0.
    Devuelve (Kw [grados/s], tau [s], t0 [s], r2)."""
    from scipy.optimize import curve_fit

    sel = (t >= t_on) & (t < t_off)
    tt, yy = t[sel] - t_on, deg[sel] - deg[sel][0]
    if len(tt) < 8:
        raise ValueError("escalon muy corto")

    def model(x, Kw, tau, t0):
        x = np.maximum(x - t0, 0.0)
        tau = max(tau, 1e-4)
        return Kw * (x - tau * (1.0 - np.exp(-x / tau)))

    v_end = np.polyfit(tt[-max(5, len(tt) // 4):], yy[-max(5, len(tt) // 4):], 1)[0]
    p0 = [v_end if v_end else 1.0, 0.05, 0.0]
    bounds = ([-np.inf, 1e-3, 0.0], [np.inf, 2.0, 0.2])
    p, _ = curve_fit(model, tt, yy, p0=p0, bounds=bounds, maxfev=20000)
    pred = model(tt, *p)
    ss = np.sum((yy - yy.mean()) ** 2)
    r2 = 1 - np.sum((yy - pred) ** 2) / ss if ss > 0 else float("nan")
    return float(p[0]), float(p[1]), float(p[2]), float(r2), tt + t_on, pred + deg[sel][0]


def an_step(run, out, cur):
    t, u, deg = run["t"], run["u"], run["deg"]
    nz = np.where(u != 0)[0]
    if len(nz) == 0:
        out["resumen"] = "El escalon no tiene u distinto de 0"
        return
    i_on, i_off = nz[0], nz[-1] + 1
    t_on, t_off = t[i_on], t[min(i_off, len(t) - 1)]
    ua = float(u[i_on])
    db = float((cur.get("_modelo") or {}).get("u0") or 0.0)   # Zona muerta identificada (RAMP / VELMAP)
    try:
        Kw, tau, t0, r2, tf, yf = fit_step(t, deg, t_on, t_off, ua)
    except Exception as e:  # noqa: BLE001
        out["resumen"] = f"No se pudo ajustar: {e}"
        return
    K = Kw / ua
    K_dz = Kw / (ua - math.copysign(db, ua)) if db and abs(ua) > db else None
    # Distancia de frenado (o rueda libre) despues del escalon
    stop = float(deg[-1] - deg[min(i_off, len(deg) - 1)])
    reached = (t_off - t_on - t0) / tau if tau > 0 else 0
    res = {"u": ua, "Kw_grados_s": _f(Kw, 3), "K": _f(K), "K_con_zona_muerta": _f(K_dz),
           "tau_s": _f(tau), "retardo_s": _f(t0), "R2": _f(r2), "frenado_grados": _f(stop, 3),
           "polo": _f(1 / tau if tau else None, 2)}
    out["resultado"] = res
    out["series"]["ajuste_t"] = tf.round(4).tolist()
    out["series"]["ajuste_deg"] = yf.round(4).tolist()
    Kd = K_dz if K_dz else K
    out["sugerido"]["_modelo"] = {"K": round(abs(Kd), 5), "tau": round(tau, 5)}
    out["sugerido"]["KFF_V"] = round(1.0 / abs(Kd), 4)       # Prealimentacion: u = vref / K + tau aref / K
    out["sugerido"]["KFF_A"] = round(tau / abs(Kd), 5)
    txt = [f"G_pos(s) = {abs(Kd):.4f} / (s ({tau:.4f} s + 1))  [grados/s por %],",
           f"es decir {abs(Kd) / tau:.3f} / (s (s + {1 / tau:.2f})).",
           f"Velocidad final {Kw:.2f} grados/s con u = {ua:+.0f} %, retardo {t0 * 1000:.0f} ms, R2 = {r2:.4f}.",
           f"Despues del escalon recorrio {stop:+.2f} grados mas."]
    if reached < 3:
        txt.append("ATENCION: el escalon duro menos de 3 tau (recortado por recorrido): usar menos u o mas tiempo.")
    if not db:
        txt.append("Sin zona muerta cargada: K incluye la zona muerta (correr RAMP primero para un modelo mejor).")
    out["resumen"] = " ".join(txt)


def an_cpr(run, out, cur):
    c, fl = run["counts"], run["flags"]
    marks = np.where(fl & 1)[0]
    fc = np.where(np.diff((fl & 2) > 0, prepend=0) > 0)[0]
    res = {"marcas": len(marks), "flancos_fc": len(fc)}
    txt = []
    cpr_cur = float(cur.get("CPR", 0) or 0)
    gear = float(cur.get("GEAR", 1) or 1)
    for name, idx in (("marcas", marks), ("fc", fc)):
        if len(idx) >= 2:
            d = np.abs(np.diff(c[idx]))
            res[f"cuentas_entre_{name}"] = [int(x) for x in d]
            res[f"media_{name}"] = _f(float(d.mean()), 1)
            res[f"desvio_{name}"] = _f(float(d.std()), 1)
    if res.get("media_marcas"):
        m = res["media_marcas"]
        txt.append(f"{len(marks)} marcas: {m:.1f} +- {res['desvio_marcas']:.1f} cuentas por vuelta del eje marcado.")
        txt.append("Si la marca esta en el eje de salida del motorreductor: CPR = ese valor. "
                   "Si esta en la junta (despues de una reduccion externa): CPR * GEAR = ese valor.")
        out["sugerido"]["CPR"] = round(m / gear, 1)
        if cpr_cur:
            txt.append(f"CPR cargado {cpr_cur:.1f} ({100 * (m / gear - cpr_cur) / cpr_cur:+.2f} %).")
    else:
        txt.append("Hacen falta al menos 2 marcas (boton MARCA cada vez que pasa la marca del eje).")
    if res.get("media_fc"):
        txt.append(f"Entre flancos del FC: {res['media_fc']:.1f} cuentas.")
    out["resultado"] = res
    out["resumen"] = " ".join(txt)


def step_metrics(t, y, t0, y0, y1, tol):
    """Sobrepico, tiempo de subida 10-90 y de establecimiento (banda tol) de un escalon y0 -> y1."""
    sel = t >= t0
    tt, yy = t[sel] - t0, y[sel]
    span = y1 - y0
    if span == 0 or len(tt) < 2:
        return {}
    n = (yy - y0) / span
    os_ = max(0.0, float(n.max() - 1.0) * 100)
    try:
        tr = float(tt[np.where(n >= 0.9)[0][0]] - tt[np.where(n >= 0.1)[0][0]])
    except IndexError:
        tr = None
    out_band = np.where(np.abs(yy - y1) > tol)[0]
    ts = float(tt[out_band[-1] + 1]) if len(out_band) and out_band[-1] + 1 < len(tt) else (
        0.0 if not len(out_band) else None)
    ess = float(np.mean(yy[-max(3, len(yy) // 10):]) - y1)
    return {"sobrepico_pct": _f(os_, 2), "t_subida_s": _f(tr, 3), "t_establecimiento_s": _f(ts, 3),
            "error_final_grados": _f(ess, 3)}


def an_pid_step(run, out, cur):
    t, deg, fl, u = run["t"], run["deg"], run["flags"], run["u"]
    on = np.where(fl & 4)[0]
    if len(on) == 0:
        out["resumen"] = "No hay escalon de referencia en los datos"
        return
    i0 = on[0]
    y0 = float(deg[max(i0 - 1, 0)])
    args = (run["meta"].get("args", "0").split() + ["0", "0", "0"])[:3]
    step = float(args[0] or 0)
    with_profile = float(args[2] or 0) != 0
    y1 = y0 + step
    tol = float(cur.get("TOL", 0.5))
    m = step_metrics(t, deg, t[i0], y0, y1, tol)
    if with_profile:
        m["nota"] = "con perfil: sobrepico y tiempos medidos contra el objetivo final"
    m["u_max_pct"] = _f(float(np.max(np.abs(u))), 2)
    out["resultado"] = m
    txt = [f"Escalon {step:+.2f} grados: sobrepico {m.get('sobrepico_pct')} %, "
           f"establecimiento {m.get('t_establecimiento_s')} s (banda {tol} grados), "
           f"error final {m.get('error_final_grados')} grados, |u| max {m['u_max_pct']} %."]
    mdl = cur.get("_modelo")
    if mdl and all(k in cur for k in ("KP", "KI", "KD")):
        sim = simulate_pid(mdl["K"], mdl["tau"], mdl.get("u0", 0), cur["KP"], cur["KI"], cur["KD"],
                           float(cur.get("U_MAX", 60)), step, float(t[-1] - t[i0]),
                           db_comp=float(cur.get("DEADBAND", 0)), tol=tol,
                           **({"vmax": float(cur.get("VMAX", 0)), "acc": float(cur.get("ACCEL", 0)),
                               "kffv": float(cur.get("KFF_V", 0)), "kffa": float(cur.get("KFF_A", 0))}
                              if with_profile else {}))
        out["series"]["sim_t"] = (np.array(sim["t"]) + t[i0]).round(4).tolist()
        out["series"]["sim_deg"] = (np.array(sim["y"]) + y0).round(4).tolist()
        txt.append("La curva simulada usa el modelo identificado y las ganancias vigentes.")
    out["resumen"] = " ".join(txt)


# =================================================================================================
# Simulacion del lazo cerrado y diseno
# =================================================================================================
def simulate_pid(K, tau, u0, kp, ki, kd, u_max, step, T=2.0, db_comp=0.0, tol=0.5, sub=8,
                 vmax=0.0, acc=0.0, kffv=0.0, kffa=0.0):
    """Planta G_pos = K / (s (tau s + 1)) con zona muerta u0 (en el actuador) y el PID del firmware
    (pid_output de dc_joints.c). Con vmax > 0 la referencia sigue el perfil VMAX / ACCEL y se aplica la
    prealimentacion KFF_V * vref + KFF_A * aref (+ DEADBAND con el signo de vref mientras se mueve)."""
    n = int(T / TM)
    h = TM / sub
    th = w = 0.0
    integ = prev_e = 0.0
    first = True
    ref = vref = 0.0
    ts, ys, us, rs = [], [], [], []
    for k in range(n):
        # Perfil (igual que profile() del firmware)
        v0 = vref
        dist = step - ref
        if vmax <= 0 or dist == 0:
            ref, vref = step, 0.0
        else:
            d = math.copysign(1.0, dist)
            if acc > 0:
                v_des = d * min(vmax, math.sqrt(2 * acc * abs(dist)))
                dv = acc * TM
                vref = v_des if abs(v_des - vref) <= dv else vref + math.copysign(dv, v_des - vref)
            else:
                vref = d * vmax
            if vref != 0 and math.copysign(1.0, vref) == d and abs(vref * TM) >= abs(dist):
                ref, vref = step, 0.0
            else:
                ref += vref * TM
        aref = min(max((vref - v0) / TM, -acc), acc) if acc > 0 and vref != 0 else 0.0
        moving = vref != 0.0
        ff_fric = moving and kffv > 0
        ff = kffv * vref + kffa * aref + (math.copysign(db_comp, vref) if ff_fric and db_comp > 0 else 0.0)
        ff = min(max(ff, -u_max), u_max)
        lo, hi = -u_max - ff, u_max - ff

        e = ref - th
        up = kp * e
        ud = 0.0 if first else (kd / TM) * (e - prev_e)
        prev_e, first = e, False
        ui = min(max(integ + ki * TM * e, lo), hi)
        uu = up + ui + ud
        if not ((uu > hi and e > 0) or (uu < lo and e < 0)):
            integ = ui
        u = min(max(up + integ + ud, lo), hi)
        if not ff_fric and db_comp > 0 and u != 0 and abs(e) > tol:
            u += math.copysign(db_comp, u)
        u = min(max(u + ff, -u_max), u_max)
        ue = 0.0 if abs(u) < u0 else u - math.copysign(u0, u)
        for _ in range(sub):
            w += (K * ue - w) * h / tau
            th += w * h
        ts.append(k * TM)
        ys.append(th)
        us.append(u)
        rs.append(ref)
    return {"t": ts, "y": ys, "u": us, "ref": rs}


def design_pid(K, tau, u0=0.0, u_max=60.0, step=10.0, tol=0.5, os_max=10.0, T=3.0, db_comp=None):
    """Busqueda en grilla de (kp, ki, kd) que minimiza el tiempo de establecimiento con sobrepico
    <= os_max. Arranca de una sintonia por asignacion de polos (polo doble en ~1/(2 tau))."""
    if db_comp is None:
        db_comp = 0.8 * u0
    # Escala natural: con kp, el lazo PD sin zona muerta tiene wn = sqrt(K kp / tau)
    wn0 = 1.0 / (2.0 * tau)
    kp0 = wn0 ** 2 * tau / K
    best = None
    for kp in kp0 * np.logspace(-1.0, 1.0, 21):
        for td in (0.0, 0.25 * tau, 0.5 * tau, tau):
            for ti_ratio in (0.0, 0.05, 0.15, 0.4):
                kd = kp * td
                ki = kp * ti_ratio / max(tau, 1e-3)
                sim = simulate_pid(K, tau, u0, kp, ki, kd, u_max, step, T, db_comp, tol)
                y = np.array(sim["y"])
                t = np.array(sim["t"])
                m = step_metrics(t, y, 0.0, 0.0, step, tol)
                ts_ = m.get("t_establecimiento_s")
                os_ = m.get("sobrepico_pct") or 0.0
                if ts_ is None:
                    cost = 100 + abs(m.get("error_final_grados") or 0)
                else:
                    cost = ts_
                if os_ > os_max:
                    cost += 10 + os_
                if best is None or cost < best[0]:
                    best = (cost, kp, ki, kd, m, sim)
    cost, kp, ki, kd, m, sim = best
    return {"KP": round(float(kp), 4), "KI": round(float(ki), 4), "KD": round(float(kd), 5),
            "DEADBAND": round(float(db_comp), 2),
            # Prealimentacion del perfil a partir del modelo (no cambia el escalon puro: ahi vref = 0)
            "KFF_V": round(1.0 / K, 4), "KFF_A": round(tau / K, 5),
            "metricas": m, "sim": {"t": [round(x, 4) for x in sim["t"]], "y": [round(x, 4) for x in sim["y"]],
                                   "u": [round(x, 3) for x in sim["u"]]}}


# =================================================================================================
def _main(argv):
    if len(argv) >= 2 and argv[1] == "--design":
        K, tau = float(argv[2]), float(argv[3])
        u0 = float(argv[4]) if len(argv) > 4 else 0.0
        umax = float(argv[5]) if len(argv) > 5 else 60.0
        d = design_pid(K, tau, u0, umax)
        d.pop("sim")
        print(json.dumps(d, indent=2))
        return
    for p in argv[1:]:
        r = analyze(load_run(p))
        print(f"== {p} ({r['tipo']})")
        print(r["resumen"])
        print(json.dumps({"resultado": r["resultado"], "sugerido": r["sugerido"]}, indent=2))


if __name__ == "__main__":
    _main(sys.argv)
