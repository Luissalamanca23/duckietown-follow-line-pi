#!/usr/bin/env python3
"""
Puente de motores: capa segura sobre drivers/duckie_motor.py.

Porta los patrones de seguridad de ~/webcontrol.py:
  - lock I2C (velocidad/PWM) separado del lock GPIO (dirección, pinctrl), para
    que un pinctrl lento NUNCA bloquee el corte de emergencia (PWM=0 por I2C).
  - watchdog en hilo propio: si no llega drive() en WATCHDOG_S -> stop().
  - odometría diferencial (x, y, theta) y RPM suavizado (EMA) desde encoders.
  - dirección del encoder fijada según el signo del comando (encoder 1 canal).

API:
    mb = MotorBridge(); mb.start()
    mb.drive(u_l, u_r)      # duty [-1, 1]; "petea" el watchdog
    mb.stop()
    st = mb.state()         # dict de telemetría
    mb.reset(); mb.close()
"""
import math
import time
import threading

from smbus2 import SMBus

from drivers import duckie_motor as dm
from config import config


class MotorBridge:
    def __init__(self, freq=1600, watchdog_s=config.WATCHDOG_S):
        self.watchdog_s = watchdog_s
        # geometría FÍSICA de odometría desde kinematics.yaml (única fuente de verdad)
        _geo = config.load_kinematics()
        self._wheel_diameter = _geo["wheel_diameter"]
        self._baseline = _geo["baseline"]
        self._i2c_lock = threading.Lock()
        self._dir_lock = threading.Lock()
        self._bus = SMBus(1)
        self._pca = dm.PCA9685(self._bus, dm.MOTOR_ADDR)
        self._pca.init(freq)
        self._left = dm.LeftMotor(self._pca)
        self._right = dm.RightMotor(self._pca)
        self._enc = dm.Encoders(wheel_diameter=self._wheel_diameter)

        self._cmd = {"left": 0.0, "right": 0.0}
        self._rpm = {"left": 0.0, "right": 0.0}
        self._odom = {"x": 0.0, "y": 0.0, "theta": 0.0}
        self._last_cmd = 0.0
        self._active = False
        self._running = False
        self._reset_evt = threading.Event()
        self._thread = None
        self._i2c_errors = 0

    # ----------------- mando -----------------
    def drive(self, left, right):
        """Aplica duty (-1..1). Dirección (GPIO) fuera del lock de I2C.
        Un glitch I2C (EREMOTEIO) NO debe tumbar el proceso: se cuenta y se sigue."""
        l, r = _clamp(left), _clamp(right)
        try:
            with self._dir_lock:
                self._right.set_dir(1 if r > 0 else (-1 if r < 0 else 0))
            with self._i2c_lock:
                self._left.run(l)
                self._right.set_speed(abs(r))
        except OSError:
            self._i2c_errors += 1
        self._enc.set_direction("left", l)
        self._enc.set_direction("right", r)
        self._cmd["left"], self._cmd["right"] = l, r
        self._last_cmd = time.time()
        self._active = (abs(l) > 0.0 or abs(r) > 0.0)

    def stop(self):
        """Corte inmediato: PWM=0 por I2C (esencial) y baja el GPIO de dirección.
        Tolerante a glitch I2C (la parada nunca debe lanzar excepción)."""
        try:
            with self._i2c_lock:
                self._left.stop()
                self._right.set_speed(0.0)
        except OSError:
            self._i2c_errors += 1
        self._cmd["left"], self._cmd["right"] = 0.0, 0.0
        self._active = False
        try:
            with self._dir_lock:
                self._right.set_dir(0)
        except OSError:
            pass

    # ----------------- hilo de fondo -----------------
    def start(self):
        if self._running:
            return
        self._running = True
        self._last_cmd = time.time()
        self._thread = threading.Thread(target=self._bg, daemon=True)
        self._thread.start()

    def _bg(self):
        last = (self._enc.ticks["left"], self._enc.ticks["right"])
        last_odom = last
        lt = time.time()
        a = 0.4
        k = math.pi * self._wheel_diameter / dm.ENC_RESOLUTION   # m por tick
        while self._running:
            time.sleep(0.05)
            now = time.time()
            if self._reset_evt.is_set():
                self._enc.reset()
                last = (0, 0); last_odom = (0, 0)
                self._odom["x"] = self._odom["y"] = self._odom["theta"] = 0.0
                self._rpm["left"] = self._rpm["right"] = 0.0
                lt = now
                self._reset_evt.clear()
                continue
            # WATCHDOG
            if self._active and (now - self._last_cmd) > self.watchdog_s:
                self.stop()
            cl, cr = self._enc.ticks["left"], self._enc.ticks["right"]
            # odometría diferencial
            dL = (cl - last_odom[0]) * k
            dR = (cr - last_odom[1]) * k
            last_odom = (cl, cr)
            if dL or dR:
                dc = (dL + dR) / 2.0
                dth = (dR - dL) / self._baseline
                th = self._odom["theta"]
                self._odom["x"] += dc * math.cos(th + dth / 2.0)
                self._odom["y"] += dc * math.sin(th + dth / 2.0)
                self._odom["theta"] = th + dth
            # rpm
            dt = now - lt
            if dt > 0:
                rl = (cl - last[0]) / dm.ENC_RESOLUTION / dt * 60.0
                rr = (cr - last[1]) / dm.ENC_RESOLUTION / dt * 60.0
                self._rpm["left"] = a * rl + (1 - a) * self._rpm["left"]
                self._rpm["right"] = a * rr + (1 - a) * self._rpm["right"]
                last = (cl, cr); lt = now

    # ----------------- estado / limpieza -----------------
    def state(self):
        return {
            "left": {"ticks": self._enc.ticks["left"],
                     "dist": round(self._enc.distance_m("left"), 3),
                     "rpm": round(self._rpm["left"], 1), "cmd": self._cmd["left"]},
            "right": {"ticks": self._enc.ticks["right"],
                      "dist": round(self._enc.distance_m("right"), 3),
                      "rpm": round(self._rpm["right"], 1), "cmd": self._cmd["right"]},
            "odom": {"x": round(self._odom["x"], 3), "y": round(self._odom["y"], 3),
                     "theta_deg": round(math.degrees(self._odom["theta"]), 1)},
            "active": self._active,
            "i2c_errors": self._i2c_errors,
        }

    def reset(self):
        self._reset_evt.set()

    def close(self):
        self._running = False
        try:
            self.stop()
        except Exception:
            pass
        try:
            self._enc.close()
        except Exception:
            pass
        try:
            self._bus.close()
        except Exception:
            pass


def _clamp(x):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return 0.0
    if x != x or x in (float("inf"), float("-inf")):
        return 0.0
    return max(-1.0, min(1.0, x))
