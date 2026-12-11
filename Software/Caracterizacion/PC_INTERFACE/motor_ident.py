"""Analisis de las pruebas del motor de rueda y diseno del PID (de RefCode/.../PC_INTERFACE/r1_ident.py).

Pruebas: STEP (escalon a lazo abierto), RAMP (zona muerta), CPR (calibracion del encoder),
PID_STEP (escalon de posicion a lazo cerrado) y VEL_STEP (escalon de velocidad a lazo cerrado).
Cada prueba descargada se guarda en runs/*.csv:
    # junta=motor
    # tipo=STEP
    # dt_ms=8
    # cpr=1980
    # gear=1
    # args=30 1000 0 0
    t_s,u_pct,counts,deg,flags,ref      (ref: grados en PID_STEP, grados/s en VEL_STEP)

Modelo: velocidad de la rueda de primer orden con zona muerta
    w_ss = K * (u - sign(u) * u0)         [grados/s],  u en % de PWM
    G_v(s) = K / (tau s + 1),   G_pos(s) = K / (s (tau s + 1))
El PID es el mismo de ../main/pid.c (Euler hacia atras, anti-windup) a Tm = 8 ms, con la
compensacion de zona muerta y la saturacion del firmware (../main/motor_test.c).

Uso por linea de comandos:
    python motor_ident.py runs/2026..._motor_STEP.csv          # analiza e imprime el resultado
    python motor_ident.py --design K tau u0 [u_max]           # disena el PID de posicion
    python motor_ident.py --design-vel K tau u0 [u_max]       # disena el PI de velocidad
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
def save_run(path: str, meta: dict, samples: list[tuple]) -> None:
    """samples: [(u_pct, counts, flags[, ref])] con periodo meta['dt_ms']."""
    dt = float(meta["dt_ms"]) / 1000.0
    scale = 360.0 / (float(meta["cpr"]) * float(meta["gear"]))
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="") as f:
        for k, v in meta.items():
            f.write(f"# {k}={v}\n")
        w = csv.writer(f)
        w.writerow(["t_s", "u_pct", "counts", "deg", "flags", "ref"])
        for i, smp in enumerate(samples):
            u, c, fl = smp[:3]
            ref = smp[3] if len(smp) > 3 else 0.0
            w.writerow([f"{i * dt:.3f}", f"{u:.2f}", c, f"{c * scale:.4f}", fl, f"{ref:.2f}"])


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
    ncol = len(rows[0]) if rows else 6
    a = np.array(rows, dtype=float).reshape(-1, ncol)
    return {
        "ref": a[:, 5] if ncol > 5 else np.zeros(len(a)),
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
    fn = {"STEP": an_step, "RAMP": an_ramp, "CPR": an_cpr, "PID_STEP": an_pid_step,
          "VEL_STEP": an_vel_step}.get(typ)
    t, u, deg = run["t"], run["u"], run["deg"]
    base = {
        "tipo": typ,
        "junta": run["meta"].get("junta"),
        "series": {"t": t.round(4).tolist(), "u": u.round(3).tolist(), "deg": deg.round(4).tolist(),
                   "vel": velocity(deg, run["dt"]).round(3).tolist(), "ref": run["ref"].round(3).tolist()},
        "resultado": {}, "sugerido": {}, "resumen": "",
    }
    if fn is None or len(t) < 3:
        base["resumen"] = "Sin analisis para esta prueba"
        return base
    fn(run, base, cur or {})
    return base


def an_ramp(run, out, cur):
    u, c, dt = run["u"], run["counts"], run["dt"]
    w = max(1, int(round(0.1 / dt)))
    moving = np.zeros(len(u), bool)
    moving[w:] = np.abs(c[w:] - c[:-w]) > 2   # Mas de 2 cuentas en 0,1 s (~4 grados/s con 1980 cuentas)
    valid = np.arange(len(u)) >= w            # Las primeras w muestras no tienen ventana completa
    # Movimiento sostenido 0,3 s (tres ventanas seguidas): el juego de la caja al cambiar de sentido (unas pocas
    # cuentas) no es un arranque
    sust = moving.copy()
    for j in (1, 2):
        sust[:-j * w] &= moving[j * w:]
        sust[-j * w:] = False
    # Separa subida / bajada en cada sentido
    du = np.diff(u, prepend=u[0])
    res = {}
    for sgn_name, s in (("pos", 1), ("neg", -1)):
        sel = (np.sign(u) == s)
        up = sel & (s * du >= 0)
        down = sel & (s * du < 0)
        ub = _first_u(u, sust, up, valid)
        idx = np.where(down & moving)[0]   # Ultimo u con movimiento en la bajada
        us = abs(float(u[idx[-1]])) if len(idx) else None
        res[f"u_arranque_{sgn_name}"] = _f(ub, 2)
        res[f"u_parada_{sgn_name}"] = _f(us, 2)
    # Velocidad de regimen en cada escalon de la subida (ultimo tercio del escalon): w = K (u - u0)
    vel = velocity(run["deg"], dt, 0.05)
    pts = []
    for a, b, uu in segments(u, min_len=3):
        if uu == 0:
            continue
        a2 = b - max(2, (b - a) // 3)
        pts.append((uu, float(np.mean(vel[a2:b]))))
    fit = [(uu, ww) for uu, ww in pts if abs(ww) > 20 and np.sign(ww) == np.sign(uu)]
    if len(fit) >= 4:
        ua, wa = np.abs(np.array(fit)).T
        K, c0 = np.polyfit(ua, wa, 1)
        res["K_rampa"] = _f(K)
        res["u0_rampa"] = _f(-c0 / K if K else None, 2)
    out["resultado"] = res
    ups = [v for v in (res["u_arranque_pos"], res["u_arranque_neg"]) if v is not None]
    txt = []
    if ups:
        # u0 del modelo: la recta w = K (u - u0) de los escalones en regimen si se pudo ajustar (no depende del
        # umbral de "se mueve"); si no, el u de arranque medio
        fit_ok = res.get("u0_rampa") is not None and 0 <= res["u0_rampa"] <= max(ups) + 2
        db = float(res["u0_rampa"]) if fit_ok else float(np.mean(ups))
        out["sugerido"]["DEADBAND"] = round(db * 0.8, 2)   # Un poco menos que la zona muerta (sin sobrecompensar)
        out["sugerido"]["_modelo"] = {"u0": round(db, 2)}
        txt.append(f"Arranca con u = +{res['u_arranque_pos']} % / -{res['u_arranque_neg']} %; "
                   f"se detiene por debajo de +{res['u_parada_pos']} % / -{res['u_parada_neg']} %.")
        txt.append(f"Zona muerta {db:.1f} % ({'recta de velocidad vs u' if fit_ok else 'u de arranque medio'}) "
                   f"-> modelo u0 = {db:.1f} %, DEADBAND sugerido {db * 0.8:.1f} %.")
        stops = [v for v in (res["u_parada_pos"], res["u_parada_neg"]) if v is not None]
        if stops and np.mean(ups) - np.mean(stops) > 3.0:
            txt.append(f"Arranca mas arriba de lo que necesita para seguir girando (friccion estatica de "
                       f"{np.mean(ups) - np.mean(stops):.0f} %): a baja velocidad el lazo arranca a los saltos; "
                       f"la velocidad minima util es la que da u = arranque.")
        if len(ups) == 2 and abs(res["u_arranque_pos"] - res["u_arranque_neg"]) > 2.0:
            txt.append("Los dos sentidos difieren mas de 2 %: revisar friccion o el montaje de la rueda.")
        if res.get("K_rampa"):
            txt.append(f"Velocidad de regimen en la escalera: K = {res['K_rampa']} grados/s por % "
                       f"(compararlo con el K del STEP).")
    else:
        txt.append("No se detecto movimiento: subir el u maximo de la rampa.")
    out["resumen"] = " ".join(txt)


def _secs(v):
    """Tiempo para el texto del resumen: None = no llego (queda fuera de la banda o del umbral)."""
    return "no llega" if v is None else f"{v} s"


def _first_u(u, moving, mask, valid):
    """|u| del primer arranque: primera muestra con movimiento despues de haber estado quieta (si la rueda venia
    girando de antes, ese movimiento no cuenta)."""
    still = np.where(mask & ~moving & valid)[0]
    if not len(still):
        return None
    idx = np.where(mask & moving)[0]
    idx = idx[idx > still[0]]
    return abs(float(u[idx[0]])) if len(idx) else None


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
    db = float((cur.get("_modelo") or {}).get("u0") or 0.0)   # Zona muerta (modelo.u0, cargada a mano)
    try:
        Kw, tau, t0, r2, tf, yf = fit_step(t, deg, t_on, t_off, ua)
    except Exception as e:  # noqa: BLE001
        out["resumen"] = f"No se pudo ajustar: {e}"
        return
    if Kw * ua < 0 and abs(Kw) > 1.0:
        enc = float(cur.get("ENC_SIGN", 1))
        out["resultado"] = {"u": ua, "Kw_grados_s": _f(Kw, 3), "R2": _f(r2)}
        out["series"]["ajuste_t"] = tf.round(4).tolist()
        out["series"]["ajuste_deg"] = yf.round(4).tolist()
        out["sugerido"]["ENC_SIGN"] = -enc
        out["resumen"] = (f"El angulo va al reves que u (u = {ua:+.0f} %, velocidad {Kw:+.1f} grados/s): "
                          f"cambiar ENC_SIGN a {-enc:+.0f} (Aplicar sugeridos) y repetir el STEP. Si ademas "
                          "la rueda gira al reves de lo deseado con u > 0, cambiar MOTOR_SIGN y ENC_SIGN juntos.")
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
        txt.append("Sin zona muerta (u0) en el modelo: K incluye la zona muerta. Para un modelo mejor, correr RAMP "
                   "y Aplicar sugeridos (carga u0), o cargarla a mano en Modelo de la rueda. Con dos STEP de distinto |u|: u0 = (u1 Kw2 - u2 Kw1) / (Kw2 - Kw1) "
                   "(Kw_grados_s y u en valor absoluto).")
    out["resumen"] = " ".join(txt)


def an_cpr(run, out, cur):
    c, fl = run["counts"], run["flags"]
    marks = np.where(fl & 1)[0]
    res = {"marcas": len(marks)}
    txt = []
    cpr_cur = float(cur.get("CPR", 0) or 0)
    gear = float(cur.get("GEAR", 1) or 1)
    for name, idx in (("marcas", marks),):
        if len(idx) >= 2:
            d = np.abs(np.diff(c[idx]))
            res[f"cuentas_entre_{name}"] = [int(x) for x in d]
            res[f"media_{name}"] = _f(float(d.mean()), 1)
            res[f"desvio_{name}"] = _f(float(d.std()), 1)
    if res.get("media_marcas"):
        m = res["media_marcas"]
        txt.append(f"{len(marks)} marcas: {m:.1f} +- {res['desvio_marcas']:.1f} cuentas por vuelta de la rueda "
                   f"(esperado 1980 = 11 PPR x 4 x 1:45).")
        ug = float(np.mean(run["u"]))
        if ug * (c[-1] - c[0]) < 0:
            txt.append("Las cuentas van al reves que u: revisar ENC_SIGN (o correr STEP, que lo sugiere).")
        out["sugerido"]["CPR"] = round(m / gear, 1)
        if cpr_cur:
            txt.append(f"CPR cargado {cpr_cur:.1f} ({100 * (m / gear - cpr_cur) / cpr_cur:+.2f} %).")
    else:
        txt.append("Hacen falta al menos 2 marcas (boton MARCA cada vez que pasa la marca del eje).")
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
           f"establecimiento {_secs(m.get('t_establecimiento_s'))} (banda {tol} grados), "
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
# Control de velocidad
# =================================================================================================
VEL_STOP = 5.0   # VEL_STOP_DEG_S del firmware


def simulate_vel(K, tau, u0, vkp, vki, u_max, step, T=2.0, kffv=0.0, db_comp=0.0, vacc=0.0, vel_n=5,
                 cpr=1980.0, gear=1.0, t_back=None, sub=8, u_static=None):
    """Lazo de velocidad del firmware (vel_step de motor_test.c) sobre la planta G_v = K / (tau s + 1) con
    zona muerta u0, encoder cuantizado (cpr * gear cuentas por vuelta) y velocidad medida en vel_n periodos.
    El objetivo es step hasta t_back (si se da) y despues 0. u_static: friccion estatica (u de arranque de RAMP);
    con la rueda quieta no arranca hasta |u| >= u_static. Devuelve t, w (real), w_med, u, ref."""
    n = int(T / TM)
    h = TM / sub
    scale = cpr * gear / 360.0
    th = w = 0.0
    integ = 0.0
    vref = 0.0
    hist = [0]
    out = {"t": [], "w": [], "w_med": [], "u": [], "ref": []}
    for k in range(n):
        t = k * TM
        target = step if t_back is None or t < t_back else 0.0
        if vacc > 0:
            dv = vacc * TM
            vref = target if abs(target - vref) <= dv else vref + math.copysign(dv, target - vref)
        else:
            vref = target
        hist.append(int(round(th * scale)))
        m = min(int(vel_n), len(hist) - 1)
        meas = (hist[-1] - hist[-1 - m]) / scale / (m * TM)
        brake = target == 0 and vref == 0 and abs(meas) < VEL_STOP
        if brake:
            u = 0.0
            integ = 0.0
        else:
            ff = kffv * vref + (math.copysign(db_comp, vref) if vref != 0 and db_comp > 0 else 0.0)
            ff = min(max(ff, -u_max), u_max)
            lo, hi = -u_max - ff, u_max - ff
            e = vref - meas
            up = vkp * e
            ui = min(max(integ + vki * TM * e, lo), hi)
            uu = up + ui
            if not ((uu > hi and e > 0) or (uu < lo and e < 0)):
                integ = ui
            u = min(max(up + integ, lo), hi)
            u = min(max(u + ff, -u_max), u_max)
        if u == 0.0:
            tgt, tc = 0.0, (0.010 if brake else tau)
        elif u_static and w == 0.0 and abs(u) < u_static:
            tgt, tc = 0.0, tau   # Pegada por friccion estatica
        else:
            tgt, tc = (0.0 if abs(u) < u0 else K * (u - math.copysign(u0, u))), tau
        for _ in range(sub):
            w_old = w
            w += (tgt - w) * h / tc
            if u_static and (w_old > 0 > w or w_old < 0 < w or (tgt == 0 and abs(w) < 1.0)):
                w = 0.0          # Se detuvo: vuelve a pegarse
            th += w * h
        out["t"].append(t)
        out["w"].append(w)
        out["w_med"].append(meas)
        out["u"].append(u)
        out["ref"].append(vref)
    return out


def _vel_metrics(t, y, step, tol):
    m = step_metrics(np.asarray(t), np.asarray(y), 0.0, 0.0, step, tol)
    return m


def design_vel(K, tau, u0=0.0, u_max=60.0, step=360.0, os_max=10.0, vel_n=5, cpr=1980.0, gear=1.0,
               ff=True, T=1.5):
    """Busqueda en grilla de (VKP, VKI) del PI de velocidad: minimiza el tiempo de establecimiento (banda 5 %)
    con sobrepico <= os_max, penalizando el ruido de u por la cuantizacion del encoder. Con ff la
    prealimentacion es KFF_V = 1/K y DEADBAND = 0.8 u0."""
    kffv = 1.0 / K if ff else 0.0
    db = 0.8 * u0
    tol = max(0.05 * abs(step), VEL_STOP)
    kp0 = 1.0 / K     # Ganancia de lazo ~1
    best = None
    for kp in kp0 * np.logspace(-1.3, 0.7, 17):
        for r in (0.25, 0.5, 1.0, 2.0, 4.0):
            ki = kp * r / max(tau, 1e-3)
            sim = simulate_vel(K, tau, u0, kp, ki, u_max, step, T, kffv, db, 0.0, vel_n, cpr, gear)
            t, y, u = np.array(sim["t"]), np.array(sim["w"]), np.array(sim["u"])
            m = _vel_metrics(t, y, step, tol)
            ts_ = m.get("t_establecimiento_s")
            os_ = m.get("sobrepico_pct") or 0.0
            cost = ts_ if ts_ is not None else 100 + abs(m.get("error_final_grados") or 0)
            if os_ > os_max:
                cost += 10 + os_
            tail = u[int(0.6 * len(u)):]
            noise = float(np.std(tail)) if len(tail) > 2 else 0.0
            cost += 0.02 * noise
            m["ruido_u_pct"] = _f(noise, 2)
            if best is None or cost < best[0]:
                best = (cost, kp, ki, m, sim)
    cost, kp, ki, m, sim = best
    m["error_final_grados_s"] = m.pop("error_final_grados", None)
    return {"VKP": round(float(kp), 5), "VKI": round(float(ki), 4), "KFF_V": round(kffv, 4),
            "DEADBAND": round(float(db), 2), "metricas": m,
            "sim": {"t": [round(x, 4) for x in sim["t"]], "y": [round(x, 3) for x in sim["w"]],
                    "u": [round(x, 3) for x in sim["u"]]}}


def an_vel_step(run, out, cur):
    t, fl, u, ref, dt = run["t"], run["flags"], run["u"], run["ref"], run["dt"]
    on = np.where(fl & 4)[0]
    if len(on) == 0:
        out["resumen"] = "No hay escalon de referencia en los datos"
        return
    i0 = on[0]
    args = (run["meta"].get("args", "0").split() + ["0", "0", "0"])[:3]
    step = float(args[0] or 0)
    dur = float(args[1] or 2000) / 1000.0
    with_ramp = float(args[2] or 0) != 0
    vel = velocity(run["deg"], dt, 0.04)
    t0 = t[i0]
    i_back = int(np.searchsorted(t, t0 + dur))
    tol = max(0.05 * abs(step), VEL_STOP)
    seg = slice(i0, max(i_back, i0 + 2))
    m = step_metrics(t[seg], vel[seg], t0, 0.0, step, tol)
    m["error_final_grados_s"] = m.pop("error_final_grados", None)
    tail = slice(i0 + int(0.75 * (i_back - i0)), i_back)
    if i_back - i0 > 8:
        m["rizado_grados_s"] = _f(float(np.std(vel[tail])), 2)
        m["u_medio_regimen_pct"] = _f(float(np.mean(u[tail])), 2)
    m["u_max_pct"] = _f(float(np.max(np.abs(u))), 2)
    if with_ramp:
        m["nota"] = "con rampa VACC: tiempos medidos contra el objetivo final"
    out["resultado"] = m
    txt = [f"Escalon de velocidad {step:+.1f} grados/s ({step / 6:+.1f} rpm): sobrepico {m.get('sobrepico_pct')} %, "
           f"subida {_secs(m.get('t_subida_s'))}, establecimiento {_secs(m.get('t_establecimiento_s'))} "
           f"(banda {tol:.1f} grados/s), error final {m.get('error_final_grados_s')} grados/s, "
           f"rizado {m.get('rizado_grados_s')} grados/s, |u| max {m['u_max_pct']} %."]
    if m["u_max_pct"] >= float(cur.get("U_MAX", 60)) - 0.01:
        txt.append("u llego a U_MAX: la velocidad pedida puede estar cerca del maximo del motor.")
    mdl = cur.get("_modelo")
    if mdl and mdl.get("K") and mdl.get("tau"):
        sim = simulate_vel(mdl["K"], mdl["tau"], mdl.get("u0", 0), float(cur.get("VKP", 0)),
                           float(cur.get("VKI", 0)), float(cur.get("U_MAX", 60)), step, float(t[-1] - t0),
                           float(cur.get("KFF_V", 0)) if cur.get("FF_ON", True) else 0.0,
                           float(cur.get("DEADBAND", 0)), float(cur.get("VACC", 0)) if with_ramp else 0.0,
                           int(cur.get("VEL_N", 5)), float(cur.get("CPR", 1980)), float(cur.get("GEAR", 1)),
                           t_back=dur)
        out["series"]["sim_t"] = (np.array(sim["t"]) + t0).round(4).tolist()
        out["series"]["sim_vel"] = np.round(sim["w"], 3).tolist()
        txt.append("La curva simulada usa el modelo identificado y las ganancias vigentes.")
    out["resumen"] = " ".join(txt)


# =================================================================================================
def _main(argv):
    if len(argv) >= 2 and argv[1] == "--design-vel":
        K, tau = float(argv[2]), float(argv[3])
        u0 = float(argv[4]) if len(argv) > 4 else 0.0
        umax = float(argv[5]) if len(argv) > 5 else 60.0
        d = design_vel(K, tau, u0, umax)
        d.pop("sim")
        print(json.dumps(d, indent=2))
        return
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
