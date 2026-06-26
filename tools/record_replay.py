#!/usr/bin/env python3
"""
Prueba de VIABILIDAD de maniobras de intersección por demostración (encoders).

Idea: conduces el duckiebot por el cruce con teleop (motores encendidos), se graba
cuánto avanzó CADA rueda (ΔsL, ΔsR) con los encoders, y al reproducir se conduce en
LAZO CERRADO sobre los encoders hasta alcanzar esas mismas distancias por rueda.

  record <nombre>   teleop por teclado; guarda ΔsL/ΔsR + pose en config/maneuvers/<nombre>.json
  replay <nombre>   reproduce en lazo cerrado (P por rueda); --repeat N mide repetibilidad
  --selftest        autochequeo del controlador + round-trip JSON, SIN hardware

Por qué teleop y no empujar a mano: el encoder es de 1 canal y toma el sentido del
ÚLTIMO comando de motor; conduciendo (motores on) el signo de los ticks es fiable.

El replay-a-distancia es robusto a un wheel_diameter mal calibrado (grabar y reproducir
usan el MISMO mapa tick->metro, el factor se cancela). La repetibilidad (σ entre
corridas) es el veredicto: pequeña => vale integrarlo al state machine.

USO (ruedas en el suelo, servicio detenido: sudo systemctl stop duckiebot-follow):
    python3 -m tools.record_replay --selftest
    python3 -m tools.record_replay record giro_derecha
    python3 -m tools.record_replay replay giro_derecha --repeat 5

# ponytail: se graba el NETO por rueda, no el perfil temporal (decisión de diseño);
# para un giro importa el punto final, no la forma exacta del arco. Subir a perfil
# temporal solo si el arco intermedio resulta importar.
"""
import os
import sys
import json
import math
import time
import argparse
import statistics

from config import config
# La lógica de replay (validada "gira perfecto") vive ahora en robot.maneuver;
# aquí se importa para no duplicarla. El record/replay/--selftest sigue siendo CLI.
from robot.maneuver import (replay_step, _reached, load_maneuver, _path,
                            MANEUVERS_DIR, TOL_M, KP, MIN_DUTY,
                            REPLAY_TIMEOUT_S, CTRL_HZ)


# ----------------- persistencia (record-only) -----------------
def save_maneuver(name, dsL, dsR, pose, speed):
    os.makedirs(MANEUVERS_DIR, exist_ok=True)
    data = {"name": name, "dsL": round(dsL, 4), "dsR": round(dsR, 4),
            "pose": pose, "speed": speed}
    with open(_path(name), "w") as f:
        json.dump(data, f, indent=2)
    return data


# ----------------- teleop por teclado (record) -----------------
def _interpret(keys, spd, spd_max):
    """Decodifica el chunk de teclas -> (cmd|None, finish, spd). WASD o flechas."""
    finish = "q" in keys
    if "+" in keys or "=" in keys:
        spd = min(spd_max, round(spd + 0.05, 2))
    if "-" in keys or "_" in keys:
        spd = max(0.10, round(spd - 0.05, 2))
    cmd = None
    if "w" in keys or "\x1b[A" in keys:   cmd = (spd, spd)       # adelante
    elif "s" in keys or "\x1b[B" in keys: cmd = (-spd, -spd)     # atrás
    elif "a" in keys or "\x1b[D" in keys: cmd = (-spd, spd)      # pivota izq (CCW)
    elif "d" in keys or "\x1b[C" in keys: cmd = (spd, -spd)      # pivota der (CW)
    elif " " in keys:                     cmd = (0.0, 0.0)       # alto
    return cmd, finish, spd


def cmd_record(a):
    import termios, tty, select               # solo en record (necesita un TTY real)
    from robot.motor_bridge import MotorBridge

    spd_max = min(0.5, config.MAX_DUTY)
    spd = min(a.speed, spd_max)
    hold = 0.25                               # s sin tecla -> alto (usa el autorepeat del teclado)

    print(f"REGISTRO '{a.name}'.  WASD o flechas para conducir, ESPACIO=alto, "
          f"+/- velocidad, Q=guardar.\n  (mantén la tecla; al soltar se detiene)")
    if not sys.stdin.isatty():
        print("[!] stdin no es un TTY: el teleop por teclado necesita una terminal real.")
        return 1

    mb = MotorBridge(); mb.start()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    cmd = (0.0, 0.0); last_key = time.time(); last_print = 0.0
    try:
        tty.setcbreak(fd)                     # cbreak: teclas al instante, Ctrl-C sigue vivo
        mb.reset(); time.sleep(0.1)
        while True:
            if select.select([sys.stdin], [], [], 0.0)[0]:
                keys = os.read(fd, 16).decode(errors="ignore")
                c, finish, spd = _interpret(keys, spd, spd_max)
                if finish:
                    break
                if c is not None:
                    cmd = c; last_key = time.time()
            if time.time() - last_key > hold:
                cmd = (0.0, 0.0)
            mb.drive(*cmd)
            now = time.time()
            if now - last_print > 0.2:
                st = mb.state()
                sys.stdout.write(
                    f"\r  v={spd:.2f}  izq={st['left']['dist']:+.3f}m "
                    f"der={st['right']['dist']:+.3f}m  θ={st['odom']['theta_deg']:+.0f}°   ")
                sys.stdout.flush(); last_print = now
            time.sleep(1.0 / CTRL_HZ)
        st = mb.state()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        mb.stop(); mb.close()

    pose = st["odom"]
    data = save_maneuver(a.name, st["left"]["dist"], st["right"]["dist"], pose, spd)
    print(f"\n\nGuardado {_path(a.name)}")
    print(f"  ΔsL={data['dsL']:+.3f} m  ΔsR={data['dsR']:+.3f} m  "
          f"pose=({pose['x']:+.3f},{pose['y']:+.3f},{pose['theta_deg']:+.0f}°)")
    return 0


# ----------------- replay en lazo cerrado -----------------
def _replay_once(mb, tL, tR, max_duty):
    mb.reset(); time.sleep(0.1)
    t0 = time.time()
    done = False
    while True:
        st = mb.state()
        uL, uR, done = replay_step(tL, tR, st["left"]["dist"], st["right"]["dist"], max_duty)
        mb.drive(uL, uR)
        if done or (time.time() - t0) > REPLAY_TIMEOUT_S:
            break
        time.sleep(1.0 / CTRL_HZ)
    mb.stop(); time.sleep(0.3)
    st = mb.state()
    return st, done


def cmd_replay(a):
    from robot.motor_bridge import MotorBridge

    m = load_maneuver(a.name)
    tL, tR = m["dsL"], m["dsR"]
    tgt = m.get("pose", {})
    max_duty = min(config.MAX_DUTY, 1.0)
    print(f"REPLAY '{a.name}': objetivo ΔsL={tL:+.3f} ΔsR={tR:+.3f}  x{a.repeat} corrida(s)")

    mb = MotorBridge(); mb.start()
    xs, ys, ths, errs = [], [], [], []
    try:
        for i in range(a.repeat):
            if i > 0:
                input(f"  [corrida {i+1}/{a.repeat}] reposiciona el robot en el inicio y ENTER...")
            st, done = _replay_once(mb, tL, tR, max_duty)
            o = st["odom"]
            mL, mR = st["left"]["dist"], st["right"]["dist"]
            xs.append(o["x"]); ys.append(o["y"]); ths.append(o["theta_deg"])
            tag = "ok" if done else "TIMEOUT"
            line = (f"  #{i+1} [{tag}] ΔsL={mL:+.3f}(obj {tL:+.3f}) "
                    f"ΔsR={mR:+.3f}(obj {tR:+.3f}) pose=({o['x']:+.3f},{o['y']:+.3f},{o['theta_deg']:+.0f}°)")
            if tgt:
                e = math.hypot(o["x"] - tgt.get("x", 0.0), o["y"] - tgt.get("y", 0.0))
                errs.append((e, o["theta_deg"] - tgt.get("theta_deg", 0.0)))
                line += f"  err_xy={e*100:.1f}cm dθ={o['theta_deg']-tgt.get('theta_deg',0.0):+.0f}°"
            print(line)
    finally:
        mb.close()

    if a.repeat > 1:
        print("\n=== Repetibilidad (σ entre corridas = veredicto) ===")
        print(f"  x:  μ={statistics.mean(xs):+.3f}  σ={statistics.pstdev(xs)*100:.1f} cm")
        print(f"  y:  μ={statistics.mean(ys):+.3f}  σ={statistics.pstdev(ys)*100:.1f} cm")
        print(f"  θ:  μ={statistics.mean(ths):+.0f}° σ={statistics.pstdev(ths):.1f}°")
        if errs:
            print(f"  error vs grabación: xy μ={statistics.mean(e for e,_ in errs)*100:.1f}cm")
    return 0


# ----------------- autochequeo sin hardware -----------------
class _FakeBridge:
    """Integra el duty comandado en distancias falsas (con asimetría) para probar
    la convergencia del controlador sin tocar motores ni encoders."""
    def __init__(self, gain=0.02, asym=1.08):
        self.mL = 0.0; self.mR = 0.0; self.gain = gain; self.asym = asym
    def drive(self, uL, uR):
        self.mL += uL * self.gain
        self.mR += uR * self.gain * self.asym     # la der avanza distinto (HAT asimétrico)
    def dist(self):
        return self.mL, self.mR


def cmd_selftest(_a):
    # 1) round-trip JSON
    import tempfile
    d = {"name": "t", "dsL": 0.123, "dsR": 0.211, "pose": {"x": 0.1, "y": 0.0, "theta_deg": -88.0}, "speed": 0.3}
    fd, p = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    with open(p, "w") as f:
        json.dump(d, f)
    with open(p) as f:
        back = json.load(f)
    os.unlink(p)
    assert back == d, "round-trip JSON cambió los datos"

    # 2) convergencia del controlador para varios objetivos (incl. firmados / pivote)
    for tL, tR in [(0.20, 0.20), (0.12, 0.30), (-0.10, 0.10), (0.30, -0.05)]:
        fb = _FakeBridge()
        max_duty = 0.5
        for _ in range(5000):
            uL, uR, done = replay_step(tL, tR, *fb.dist(), max_duty)
            fb.drive(uL, uR)
            if done:
                break
        mL, mR = fb.dist()
        assert done, f"no convergió para ({tL},{tR})"
        # llegada direccional: dentro de tol + un paso de overshoot, sin pasarse al revés
        assert abs(mL - tL) <= TOL_M + max_duty * fb.gain, f"izq lejos: {mL} vs {tL}"
        assert abs(mR - tR) <= TOL_M + max_duty * fb.gain * fb.asym, f"der lejos: {mR} vs {tR}"

    # 3) un objetivo ya alcanzado no ordena moverse
    uL, uR, done = replay_step(0.10, 0.10, 0.10, 0.10, 0.5)
    assert done and uL == 0.0 and uR == 0.0, "objetivo alcanzado no debería comandar duty"

    print("selftest OK: round-trip JSON + convergencia del lazo P + parada en objetivo.")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Grabar/reproducir maniobras de intersección por encoders.")
    ap.add_argument("--selftest", action="store_true", help="autochequeo sin hardware y sale")
    sub = ap.add_subparsers(dest="cmd")
    r = sub.add_parser("record", help="teleop por teclado y guarda la maniobra")
    r.add_argument("name")
    r.add_argument("--speed", type=float, default=0.3)
    p = sub.add_parser("replay", help="reproduce la maniobra en lazo cerrado")
    p.add_argument("name")
    p.add_argument("--repeat", type=int, default=1)
    a = ap.parse_args()

    if a.selftest:
        return cmd_selftest(a)
    if a.cmd == "record":
        return cmd_record(a)
    if a.cmd == "replay":
        return cmd_replay(a)
    ap.print_help()
    return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nInterrumpido.")
        sys.exit(1)
