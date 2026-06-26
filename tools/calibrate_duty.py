#!/usr/bin/env python3
"""
Calibración cinemática: mide la relación duty -> velocidad real (m/s) de cada
rueda con los encoders y sugiere gain / trim / k para config/kinematics.yaml.

Modelo de Duckietown:  v_rueda = duty * radius * k / (gain ± trim)
  -> pendiente medida  s = dv/d(duty) = radius * k / (gain ± trim)
  -> trim iguala L/R ;  k fija la escala para que v comandada ≈ v real.

USO (ruedas EN EL SUELO, tramo recto y despejado; el robot avanzará):
    python3 -m tools.calibrate_duty --duties 0.25 0.35 0.45 --dur 1.2
    python3 -m tools.calibrate_duty --write        # además escribe el YAML

Empezar con duties bajos. Ctrl-C detiene los motores.
"""
import sys
import time
import argparse

from robot.motor_bridge import MotorBridge
from config import config


def _fit_slope(xs, ys):
    """Mínimos cuadrados forzando recta por el origen (v=0 a duty=0): s = Σxy/Σxx."""
    sxx = sum(x * x for x in xs)
    sxy = sum(x * y for x, y in zip(xs, ys))
    return sxy / sxx if sxx > 0 else 0.0


def measure(mb, duty, dur, settle=0.3, hz=20.0):
    mb.reset()
    time.sleep(0.05)
    # settle: arranca y alcanza régimen. Hay que llamar drive() CADA ciclo: el
    # watchdog (0.5 s) corta el motor si no, y la medida sale basura.
    t0 = time.time()
    while time.time() - t0 < settle:
        mb.drive(duty, duty); time.sleep(1.0 / hz)
    st0 = mb.state()
    d0l, d0r = st0["left"]["dist"], st0["right"]["dist"]
    # ventana de medición YA en régimen (excluye la rampa de arranque)
    tA = time.time()
    while time.time() - tA < dur:
        mb.drive(duty, duty); time.sleep(1.0 / hz)
    win = time.time() - tA
    st1 = mb.state()
    mb.stop()
    time.sleep(0.4)
    dl = abs(st1["left"]["dist"] - d0l)
    dr = abs(st1["right"]["dist"] - d0r)
    return dl / win, dr / win   # m/s en régimen por rueda


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duties", type=float, nargs="+",
                    default=[0.25, 0.35, 0.45])
    ap.add_argument("--dur", type=float, default=1.2)
    ap.add_argument("--write", action="store_true",
                    help="escribe los valores sugeridos en config/kinematics.yaml")
    a = ap.parse_args()

    k0 = config.load_kinematics()
    radius = k0["radius"]
    mb = MotorBridge()
    mb.start()

    vl, vr = [], []
    try:
        for d in a.duties:
            sl, sr = measure(mb, d, a.dur)
            vl.append(sl); vr.append(sr)
            print(f"  duty={d:.2f} -> v_izq={sl:.3f} m/s  v_der={sr:.3f} m/s")
    except KeyboardInterrupt:
        pass
    finally:
        mb.close()

    slope_l = _fit_slope(a.duties, vl)
    slope_r = _fit_slope(a.duties, vr)
    if slope_l <= 0 or slope_r <= 0:
        print("\n[!] Pendiente no válida (¿ruedas en el aire o sin moverse?). Aborta.")
        return 1

    # trim equilibra L/R. En kinematics 'recto' usa u_l ∝ (gain-trim), u_r ∝ (gain+trim);
    # igualar velocidades exige u_l/u_r = s_r/s_l  ->  trim = (s_l - s_r)/(s_l + s_r).
    # (Si la izq mide más rápida -> trim POSITIVO: da más duty a la derecha y endereza.)
    gain = 1.0
    trim = (slope_l - slope_r) / (slope_l + slope_r)
    # k por rueda (con el trim correcto deben COINCIDIR):  s = radius*k/(gain±trim)
    k_l = slope_l * (gain - trim) / radius
    k_r = slope_r * (gain + trim) / radius
    k = (k_l + k_r) / 2.0
    assert abs(k_l - k_r) < 1e-6 * max(k_l, k_r), "trim/k inconsistentes (¿signo de trim?)"

    print("\n=== Sugerencia de calibración ===")
    print(f"  pendiente izq = {slope_l:.3f} (m/s)/duty | der = {slope_r:.3f}")
    print(f"  gain={gain:.3f}  trim={trim:+.4f}  k={k:.2f}  (radius={radius})")

    if a.write:
        # writer común: preserva baseline/wheel_diameter/radius/limit, solo pisa gain/trim/k
        config.write_kinematics({"gain": gain, "trim": trim, "k": k})
        print(f"  -> escrito en {config.KINEMATICS_YAML}")
    else:
        print("  (usa --write para guardar en config/kinematics.yaml)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
