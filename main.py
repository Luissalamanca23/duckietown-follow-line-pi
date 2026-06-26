#!/usr/bin/env python3
"""
Seguidor de línea — lazo de control principal (controlado por la web).

El proceso corre SIEMPRE: cámara + visión + máquina de estados + luces + web.
La web (webapp.py, :8082) deja "intenciones" en ControlState; aquí se aplican.
Arranca DETENIDO (desarmado) y en modo SIM por seguridad: los motores no se
mueven hasta pulsar Iniciar con el modo en REAL.

Estados: FOLLOW_LINE -> STOP_AT_RED -> TURNING -> FOLLOW_LINE.
Flujo: cámara -> SM (visión+PID / rojo / giro) -> (v,ω) -> cinemática -> motores
       (solo si armado+real) + luces + telemetría/overlay web.

Uso:
    python3 main.py                 # web en :8082; arranca detenido (SIM)
    python3 main.py --no-motors     # nunca crea MotorBridge (banco sin motores)
    python3 main.py --dry-run       # alias de --no-motors
    python3 main.py --no-leds / --no-web / --no-intersections
"""
import os
import sys
import json
import time
import signal
import argparse

from drivers.camera import Camera
from robot.vision import Vision
from robot.controller import PIDController
from robot.kinematics import Kinematics
from robot.route_manager import RouteManager
from robot.turn_controller import TurnController
from robot.state_machine import LineFollowerSM
from robot.control_state import ControlState
from config import config

# Persistencia de ajustes afinados (sobreviven a reinicios del servicio)
RUNTIME_FILE = os.path.join(os.path.dirname(config.__file__), "runtime.json")


def _load_runtime():
    try:
        with open(RUNTIME_FILE) as f:
            return json.load(f)
    except Exception:
        return {}


def _save_runtime(hsv, speed, red=None):
    try:
        data = {"hsv": {"lower": list(hsv[0]), "upper": list(hsv[1])},
                "speed": speed}
        if red is not None:
            data["hsv_red"] = [list(a) for a in red]   # 4 rangos del rojo
        with open(RUNTIME_FILE, "w") as f:
            json.dump(data, f)
    except Exception:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-web", action="store_true")
    ap.add_argument("--no-leds", action="store_true")
    ap.add_argument("--no-oled", action="store_true")
    ap.add_argument("--no-qr", action="store_true")
    ap.add_argument("--no-motors", action="store_true", help="no crea MotorBridge")
    ap.add_argument("--dry-run", action="store_true", help="alias de --no-motors")
    ap.add_argument("--no-intersections", action="store_true")
    ap.add_argument("--route", default=config.DEFAULT_ROUTE)
    ap.add_argument("--loop-route", action="store_true")
    ap.add_argument("--mode", choices=["sim", "real"], default="sim")
    ap.add_argument("--speed", type=float, default=config.V_NOMINAL)
    ap.add_argument("--max-duty", type=float, default=config.MAX_DUTY)
    a = ap.parse_args()

    cam = Camera().start()
    vision = Vision()
    pid = PIDController()
    kin = Kinematics()
    kin.max_duty = min(kin.limit, a.max_duty)
    route = RouteManager(path=a.route, loop=a.loop_route)
    turn = TurnController()
    sm = LineFollowerSM(vision, pid, kin, route, turn,
                        enable_intersections=not a.no_intersections,
                        v_nominal=a.speed)
    cs = ControlState(speed=a.speed, mode=a.mode)

    # recuperar HSV/velocidad afinados de una corrida previa (sobreviven a reinicios)
    _rt = _load_runtime()
    if _rt.get("hsv"):
        try:
            vision.set_hsv(_rt["hsv"]["lower"], _rt["hsv"]["upper"])
            print(f"HSV recuperado: {vision.get_hsv()}")
        except Exception:
            pass
    if _rt.get("hsv_red"):
        try:
            vision.set_red_hsv(*_rt["hsv_red"])
            print(f"HSV rojo recuperado: {vision.get_red_hsv()}")
        except Exception:
            pass
    if _rt.get("speed") is not None:
        cs.set_speed(_rt["speed"])
        sm.v_nominal = _rt["speed"]

    mb = None
    if not (a.no_motors or a.dry_run):
        try:
            from robot.motor_bridge import MotorBridge
            mb = MotorBridge()
            mb.start()
            print("Motores listos (arranca DESARMADO).")
        except Exception as e:
            print(f"[warn] motores no disponibles ({e}); modo SIM forzado")
            cs.set_mode("sim")

    led = None
    if not a.no_leds and config.ENABLE_LEDS:
        try:
            from robot.led_controller import LedController
            led = LedController(blink_hz=config.LED_BLINK_HZ)
        except Exception as e:
            print(f"[warn] luces no disponibles: {e}")

    oled = None
    if not a.no_oled and config.ENABLE_OLED:
        try:
            from robot.oled import OledDisplay

            def _oled_state():
                s = cs.snapshot()
                info = s.get("info") or {}
                det = s.get("det")
                m = s.get("motors")
                dt = s.get("dt") or 0.0
                return {"state": info.get("state", "FOLLOW_LINE"),
                        "action": info.get("action"),
                        "mode": s["mode"], "armed": s["armed"], "estop": s["estop"],
                        "v": s["v"], "omega": s["omega"],
                        "u_l": s["u_l"], "u_r": s["u_r"],
                        "fps": round(1.0 / dt) if dt > 0 else 0,
                        "found": bool(det and det.found),
                        "yellow_px": (det.yellow_px if det else 0),
                        "red_frac": info.get("red_frac", 0.0),
                        "route": info.get("route"), "qr": info.get("qr"),
                        "rpm": ((m["left"]["rpm"], m["right"]["rpm"]) if m else None),
                        "theta": (m["odom"]["theta_deg"] if m else None),
                        "i2c_err": (m.get("i2c_errors") if m else None)}

            oled = OledDisplay(_oled_state).start()
            print("OLED activa (SSD1306 0x%02X)" % config.OLED_ADDR)
        except Exception as e:
            print(f"[warn] OLED no disponible ({e}); sigo sin pantalla")

    qr_worker = None
    if not a.no_qr and config.ENABLE_QR:
        try:
            from robot.qr import QRWorker
            qr_worker = QRWorker(cam.capture_full, sm.trigger_qr,
                                 rate_hz=config.QR_RATE_HZ, cooldown_s=config.QR_COOLDOWN_S)
            qr_worker.start()
            print("QR activo (pyzbar)")
        except Exception as e:
            print(f"[warn] QR no disponible: {e}")

    web = None
    if not a.no_web:
        try:
            from webapp import WebApp
            web = WebApp(cs, vision).start()
            print("Web en http://<IP-de-la-Pi>:8082")
        except Exception as e:
            print(f"[warn] web no disponible: {e}")

    stop_flag = {"stop": False}
    signal.signal(signal.SIGINT, lambda *_: stop_flag.update(stop=True))
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.update(stop=True))

    print(f"Listo. mode={a.mode} intersecciones={not a.no_intersections} | Ctrl-C para salir")
    prev_t = time.time()
    last_save = prev_t
    saved_speed = cs.speed_now()
    consec_err = 0
    try:
        while not stop_flag["stop"]:
            try:
                frame = cam.capture()
                now = time.time()
                dt = now - prev_t
                prev_t = now

                # --- comandos de la web (con persistencia de lo afinado) ---
                r = cs.take_route()
                if r is not None:
                    route.set_commands(r)
                hsv = cs.take_hsv()
                if hsv is not None:
                    vision.set_hsv(*hsv)
                    _save_runtime(vision.get_hsv(), cs.speed_now(), vision.get_red_hsv())
                red = cs.take_hsv_red()
                if red is not None:
                    vision.set_red_hsv(*red)        # ROJO -> rangos de intersección, NO el amarillo
                    _save_runtime(vision.get_hsv(), cs.speed_now(), vision.get_red_hsv())
                if cs.take_reset() and mb is not None:
                    mb.reset()
                sm.v_nominal = cs.speed_now()
                if cs.speed_now() != saved_speed and (now - last_save) > 2.0:
                    saved_speed = cs.speed_now()
                    last_save = now
                    _save_runtime(vision.get_hsv(), saved_speed, vision.get_red_hsv())

                # --- decisión de control ---
                # encoders ANTES del update: el replay de maniobra los usa para el
                # lazo cerrado (None si no hay motores -> cae al arco abierto).
                motors = mb.state() if mb is not None else None
                v, omega, det, info = sm.update(frame, dt, now, motors)
                if sm.take_odom_reset() and mb is not None:
                    mb.reset()             # re-ancla odometría al confirmar la base (QR-00)
                info["route"] = {"completed": route.route_index,
                                 "total": len(route.route), "commands": route.route}
                if qr_worker is not None:
                    info["qr_last"] = qr_worker.last_seen
                u_l, u_r = kin.vw_to_duty(v, omega)        # intención (lo que haría)
                # durante una maniobra el SM entrega duty por rueda directo: salta la
                # cinemática (el lazo cerrado por encoders ya fija ambas ruedas).
                _duty = info.get("duty")
                if _duty is not None:
                    u_l, u_r = _duty

                drive_ok, _mode = cs.drive_gate()
                man_active, man_l, man_r = cs.manual_state()
                # No integres con el robot quieto (desarmado/SIM/manual): el
                # integral se cargaría contra una línea fija y daría un tirón al
                # armar. prev_diff se mantiene -> sin golpe de derivada al arrancar.
                if not drive_ok:
                    pid.integral = 0.0
                if mb is not None:
                    if man_active:
                        mb.drive(man_l, man_r)      # control manual tiene prioridad
                    elif drive_ok:
                        mb.drive(u_l, u_r)
                    else:
                        mb.drive(0.0, 0.0)

                if led is not None:
                    led.update(info.get("state", "FOLLOW_LINE"), info.get("action"), now, info)

                cs.publish(frame, det, info, v, omega, u_l, u_r, dt, motors, vision.get_hsv())
                consec_err = 0
            except Exception as e:
                # un glitch transitorio (I2C/cámara/cv2) NO debe tumbar el proceso
                consec_err += 1
                prev_t = time.time()           # evita un dt gigante tras el fallo
                if consec_err <= 3 or consec_err % 30 == 0:
                    print(f"[loop warn] {type(e).__name__}: {e} (consec={consec_err})")
                if consec_err > 200:           # fallo persistente -> dejar reiniciar
                    raise
                time.sleep(0.02)
    finally:
        if qr_worker is not None:
            qr_worker.stop()
        if oled is not None:
            oled.close()
        if led is not None:
            led.off(); led.close()
        if mb is not None:
            mb.close()
        cam.close()
        print("\nDetenido.")


if __name__ == "__main__":
    sys.exit(main())
