"""Ajuste de la gravedad del hombro (GRAV, GRAV_OFS) a partir de varias pruebas RAMP.

En cada RAMP, la asimetria entre sentidos es la gravedad en ese angulo:
    g(q) = (u_arranque_pos - u_arranque_neg) / 2          [% de PWM]
y el firmware la compensa con  GRAV * cos(q + GRAV_OFS).  Se ajusta por minimos cuadrados
    g = A cos q + B sin q   ->   GRAV = sqrt(A^2 + B^2),  GRAV_OFS = atan2(-B, A)

El angulo q de cada prueba sale de "deg0" (angulo del hombro al empezar, lo guarda r1_web.py) mas el
angulo medio recorrido durante la prueba. Para corridas viejas sin deg0, darlo a mano: archivo@angulo.

Uso:
    python r1_grav.py                                  # todas las runs/*_hombro_RAMP.csv con deg0
    python r1_grav.py runs/a.csv@20 runs/b.csv@45 ...  # angulo a mano
    python r1_grav.py --write                          # ademas guarda GRAV y GRAV_OFS en motor_params.json
    python r1_grav.py --plot                           # grafico en analisis/gravedad_hombro.png (matplotlib)

Requisitos: el cero del hombro tiene que estar en la horizontal (Fijar cero con el brazo horizontal) y el codo
estirado en todas las pruebas.
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

import r1_ident

HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS = os.path.join(HERE, "motor_params.json")


def breakaway(run: dict) -> tuple[float | None, float | None]:
    """|u| con el que la junta arranca en cada sentido, partiendo de quieta.

    A diferencia de r1_ident.an_ramp, en cada sentido primero espera a que la junta este quieta: al pasar
    a la rampa negativa el brazo todavia sube por inercia y eso no es un arranque."""
    u, deg, dt = run["u"], run["deg"], run["dt"]
    w = max(1, int(round(0.1 / dt)))           # ventana de 0.1 s
    thr = 0.05                                 # grados en la ventana = se mueve
    d = np.zeros(len(u))
    d[w:] = deg[w:] - deg[:-w]
    res = []
    for s in (1, -1):
        idx = np.where(np.sign(u) == s)[0]
        if not len(idx):
            res.append(None)
            continue
        found = None
        still = False
        for i in idx:
            if not still:
                still = abs(d[i]) < thr / 2    # primero quieta
                continue
            # Despues se mueve en el sentido de u y sigue moviendose (no un rebote del engranaje)
            j = min(i + 3 * w, len(deg) - 1)
            if s * d[i] > thr and s * (deg[j] - deg[i]) > 0.3:
                found = abs(float(u[i - w // 2]))   # u a mitad de la ventana (la deteccion se atrasa)
                break
        res.append(found)
    return res[0], res[1]


def measure(path: str, angle: float | None) -> dict | None:
    run = r1_ident.load_run(path)
    if run["meta"].get("tipo", "").upper() != "RAMP":
        print(f"  {run['name']}: no es RAMP, se salta")
        return None
    if angle is None:
        d0 = run["meta"].get("deg0", "")
        try:
            angle = float(d0)
        except ValueError:
            print(f"  {run['name']}: sin deg0 (corrida vieja o sin cero); usar {run['name']}@angulo")
            return None
        # deg del CSV puede ser absoluto (cuentas desde el cero) o relativo: se usa solo lo recorrido
        angle += float(np.mean(run["deg"] - run["deg"][0]))
    up, un = breakaway(run)
    if up is None or un is None:
        print(f"  {run['name']}: no se movio en los dos sentidos (subir el u max de la rampa)")
        return None
    g = (up - un) / 2.0
    fr = (up + un) / 2.0
    print(f"  {run['name']}: q = {angle:7.2f} deg   u+ = {up:5.2f}   u- = {un:5.2f}   g = {g:+6.2f} %"
          f"   friccion = {fr:5.2f} %")
    return {"name": run["name"], "q": angle, "g": g, "fric": fr}


def fit(pts: list[dict]) -> tuple[float, float, float]:
    q = np.radians([p["q"] for p in pts])
    g = np.array([p["g"] for p in pts])
    if len(pts) == 1 or np.ptp(q) < math.radians(15):
        # Un solo angulo (o muy juntos): se supone GRAV_OFS = 0
        A = float(np.sum(g * np.cos(q)) / np.sum(np.cos(q) ** 2))
        B = 0.0
        print("Aviso: angulos muy juntos, se fija GRAV_OFS = 0. Medir en mas angulos (-10..90 deg).")
    else:
        M = np.column_stack([np.cos(q), np.sin(q)])
        (A, B), *_ = np.linalg.lstsq(M, g, rcond=None)
    grav = math.hypot(A, B)
    ofs = math.degrees(math.atan2(-B, A))
    res = g - grav * np.cos(q + math.radians(ofs))
    rms = float(np.sqrt(np.mean(res ** 2)))
    return grav, ofs, rms


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="*", help="archivo.csv o archivo.csv@angulo (por defecto runs/*_hombro_RAMP.csv)")
    ap.add_argument("--write", action="store_true", help="guardar GRAV y GRAV_OFS en motor_params.json")
    ap.add_argument("--plot", action="store_true", help="guardar analisis/gravedad_hombro.png")
    a = ap.parse_args()

    items = a.runs or sorted(glob.glob(os.path.join(HERE, "runs", "*_hombro_RAMP.csv")))
    pts = []
    print("Pruebas RAMP del hombro:")
    for it in items:
        path, _, ang = it.partition("@")
        p = measure(path, float(ang) if ang else None)
        if p:
            pts.append(p)
    if not pts:
        print("No hay pruebas utilizables.")
        return 1

    grav, ofs, rms = fit(pts)
    print(f"\nGRAV = {grav:.2f} %   GRAV_OFS = {ofs:.1f} deg   (error rms del ajuste {rms:.2f} %, {len(pts)} puntos)")
    if grav > 60:
        print("Aviso: GRAV mayor que U_MAX (60 %): el motor no alcanza a sostener el brazo.")

    if a.plot:
        try:
            import matplotlib

            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            print("Sin matplotlib: pip install matplotlib para el grafico")
        else:
            qq = np.linspace(-30, 110, 200)
            fig, ax = plt.subplots(figsize=(7, 4))
            ax.plot([p["q"] for p in pts], [p["g"] for p in pts], "o", label="medido (RAMP)")
            ax.plot(qq, grav * np.cos(np.radians(qq + ofs)), "-",
                    label=f"GRAV cos(q + OFS): {grav:.1f} %, {ofs:.1f}°")
            ax.axhline(0, color="0.7", lw=0.8)
            ax.set_xlabel("q2 hombro [°]")
            ax.set_ylabel("u de gravedad [% PWM]")
            ax.grid(alpha=0.3)
            ax.legend()
            os.makedirs(os.path.join(HERE, "analisis"), exist_ok=True)
            out = os.path.join(HERE, "analisis", "gravedad_hombro.png")
            fig.tight_layout()
            fig.savefig(out, dpi=120)
            print(f"Grafico: {out}")

    if a.write:
        with open(PARAMS, encoding="utf-8") as f:
            data = json.load(f)
        data["HOMBRO"]["GRAV"] = round(grav, 2)
        data["HOMBRO"]["GRAV_OFS"] = round(ofs, 1)
        with open(PARAMS, "w", encoding="utf-8", newline="") as f:   # Mismo formato que r1_web.py
            json.dump(data, f, indent=2, sort_keys=True)
        print("Guardado en motor_params.json. Siguiente: ../../Test_integrado_control_LC/tools/gen_motor_params.py"
              " y reflashear el MAIN de LC.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
