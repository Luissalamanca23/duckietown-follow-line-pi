#!/usr/bin/env python3
"""
Calibración guiada de la GEOMETRÍA FÍSICA de odometría (NO del camino de comando):

  straight -> wheel_diameter   (distancia recta del encoder vs cinta métrica)
  spin     -> baseline         (giro en el sitio: ángulo del encoder vs ángulo real)

Escribe en config/kinematics.yaml con el writer común (config.write_kinematics),
que NO pisa gain/trim/k/radius (esos los calibra tools/calibrate_duty.py).

Por qué aquí y no en 'radius': 'radius' del YAML es del camino de COMANDO (ficticio,
lo absorben gain/k). La odometría usa el diámetro REAL de rueda y la separación REAL
entre ruedas; son los que corrige este tool.

USO (ruedas EN EL SUELO, espacio despejado, y el servicio DETENIDO:
     sudo systemctl stop duckiebot-follow):

    # 1) recta: deja que avance, mide con cinta cuánto avanzó, teclea el valor
    python3 -m tools.calibrate_odometry straight --duty 0.3 --dur 1.5 --write

    # 2) giro en el sitio: deja que gire, mide el ángulo REAL barrido, tecléalo
    #    (gira varias vueltas y multiplica: más vueltas = menos error de medición)
    python3 -m tools.calibrate_odometry spin --duty 0.3 --dur 2.0 --write

Ctrl-C detiene los motores. Las dos calibraciones son independientes (el factor de
diámetro se cancela en θ), así que el orden no afecta la corrección de baseline.
"""
import sys
import math
import time
import argparse

from robot.motor_bridge import MotorBridge
from config import config


def _drive_for(mb, l, r, secs, hz=20.0):
    """Conduce 'secs' segundos peteando el watchdog (drive cada ciclo). Sin esto, el
    watchdog de 0.5 s corta el motor a mitad de la maniobra y la medida sale corta."""
    t0 = time.time()
    while time.time() - t0 < secs:
        mb.drive(l, r)
        time.sleep(1.0 / hz)


def _ask_float(prompt, given):
    if given is not None:
        return given
    while True:
        try:
            return float(input(prompt).strip())
        except (ValueError, EOFError):
            print("  número no válido, intenta de nuevo.")


def run_straight(a):
    mb = MotorBridge(); mb.start()
    try:
        mb.reset(); time.sleep(0.1)
        print(f"Avanzando recto: duty={a.duty} por {a.dur}s ...")
        _drive_for(mb, a.duty, a.duty, a.dur)
        mb.stop(); time.sleep(0.3)
        st = mb.state()
    finally:
        mb.close()

    dl = abs(st["left"]["dist"]); dr = abs(st["right"]["dist"])
    enc = (dl + dr) / 2.0
    print(f"  encoder: izq={dl*100:.1f} cm  der={dr*100:.1f} cm  centro={enc*100:.1f} cm")
    if abs(dl - dr) > 0.15 * enc:
        print("  (nota: izq != der es la asimetría del HAT -> corrige 'trim' con "
              "tools.calibrate_duty; no afecta esta calibración de diámetro.)")
    if enc <= 0:
        print("[!] El encoder no registró avance (¿ruedas en el aire?). Aborta.")
        return 1
    if enc < 0.20:
        print("  (tramo corto: el patinaje del arranque sesga la medida. Para "
              "precisión usa 'roll' empujando ≥50 cm a mano.)")

    real_cm = _ask_float("  Distancia REAL medida con cinta (cm): ", a.measured)
    real = real_cm / 100.0
    geo = config.load_kinematics()
    new_d = geo["wheel_diameter"] * real / enc
    print(f"\n  wheel_diameter: {geo['wheel_diameter']*100:.2f} cm -> {new_d*100:.2f} cm "
          f"(factor {real / enc:.3f})")
    if a.write:
        config.write_kinematics({"wheel_diameter": new_d})
        print(f"  -> escrito en {config.KINEMATICS_YAML}")
    else:
        print("  (usa --write para guardar)")
    return 0


def run_roll(a):
    """Empuje a mano (motores apagados, SIN patinaje): el método más preciso."""
    mb = MotorBridge(); mb.start()
    try:
        mb.reset(); time.sleep(0.1)
        input("  Empuja el robot en LÍNEA RECTA hacia adelante una distancia medida "
              "(≥50 cm) y pulsa ENTER...")
        st = mb.state()
    finally:
        mb.close()

    dl = abs(st["left"]["dist"]); dr = abs(st["right"]["dist"])
    enc = (dl + dr) / 2.0
    print(f"  encoder: izq={dl*100:.1f} cm  der={dr*100:.1f} cm  centro={enc*100:.1f} cm")
    if enc <= 0:
        print("[!] El encoder no registró giro (¿empujaste? ¿ruedas patinan en liso?). Aborta.")
        return 1

    real_cm = _ask_float("  Distancia REAL empujada (cm): ", a.measured)
    real = real_cm / 100.0
    geo = config.load_kinematics()
    new_d = geo["wheel_diameter"] * real / enc
    print(f"\n  wheel_diameter -> {new_d*100:.2f} cm  "
          f"(independiente del valor previo; factor {real / enc:.3f})")
    if a.write:
        config.write_kinematics({"wheel_diameter": new_d})
        print(f"  -> escrito en {config.KINEMATICS_YAML}")
    else:
        print("  (usa --write para guardar)")
    return 0


def run_spin(a):
    mb = MotorBridge(); mb.start()
    try:
        mb.reset(); time.sleep(0.1)
        print(f"Girando en el sitio (CCW): duty={a.duty} por {a.dur}s ...")
        _drive_for(mb, -a.duty, a.duty, a.dur)
        mb.stop(); time.sleep(0.3)
        st = mb.state()
    finally:
        mb.close()

    dl = st["left"]["dist"]; dr = st["right"]["dist"]   # firmados, en m
    print(f"  encoder: izq={dl*100:+.1f} cm  der={dr*100:+.1f} cm  θ_odom={st['odom']['theta_deg']:+.1f}°")
    if abs(dr - dl) < 1e-4:
        print("[!] Sin giro diferencial (¿ruedas en el aire?). Aborta.")
        return 1

    real = _ask_float("  Ángulo REAL barrido en grados (CCW +, p.ej. 360): ", a.degrees)
    if abs(real) < 1e-6:
        print("[!] Ángulo real 0. Aborta.")
        return 1

    # Pivote: θ = (sR - sL) / baseline  ->  baseline = (dR - dL) / θ_rad  (medición directa)
    baseline_new = (dr - dl) / math.radians(real)
    geo = config.load_kinematics()
    print(f"\n  baseline: {geo['baseline']:.4f} -> {baseline_new:.4f} m")
    if baseline_new <= 0:
        print("[!] baseline calculada no positiva (¿signo del ángulo al revés?). Aborta.")
        return 1
    if a.write:
        config.write_kinematics({"baseline": baseline_new})
        print(f"  -> escrito en {config.KINEMATICS_YAML}")
    else:
        print("  (usa --write para guardar)")
    return 0


def main():
    ap = argparse.ArgumentParser(
        description="Calibración de odometría (wheel_diameter, baseline) por encoders.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("straight", help="calibra wheel_diameter con un tramo recto")
    s.add_argument("--duty", type=float, default=0.3)
    s.add_argument("--dur", type=float, default=1.5)
    s.add_argument("--measured", type=float, default=None,
                   help="distancia real en cm (si se omite, la pregunta tras el avance)")
    s.add_argument("--write", action="store_true")

    rl = sub.add_parser("roll", help="calibra wheel_diameter empujando a mano (MÁS PRECISO)")
    rl.add_argument("--measured", type=float, default=None,
                    help="distancia real empujada en cm (si se omite, la pregunta)")
    rl.add_argument("--write", action="store_true")

    p = sub.add_parser("spin", help="calibra baseline con un giro en el sitio")
    p.add_argument("--duty", type=float, default=0.3)
    p.add_argument("--dur", type=float, default=2.0)
    p.add_argument("--degrees", type=float, default=None,
                   help="ángulo real CCW en ° (si se omite, lo pregunta tras el giro)")
    p.add_argument("--write", action="store_true")

    a = ap.parse_args()
    try:
        if a.cmd == "straight":
            return run_straight(a)
        if a.cmd == "roll":
            return run_roll(a)
        return run_spin(a)
    except KeyboardInterrupt:
        print("\nInterrumpido.")
        return 1


if __name__ == "__main__":
    sys.exit(main())
