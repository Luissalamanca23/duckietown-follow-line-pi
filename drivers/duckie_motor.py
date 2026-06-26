#!/usr/bin/env python3
"""
Control de motores + lectura de encoders del HAT de Duckietown "DTHUT v3.15"
(HATv3) vía I2C + GPIO, sin el stack de Duckietown.  Raspberry Pi 5.

Hardware (verificado en esta placa):
  - Bus I2C del header de 40 pines = /dev/i2c-1
  - PCA9685(-emulado) @ 0x60  -> MOTORES (+ puente H TB6612)
  - PCA9685(-emulado) @ 0x40  -> LEDs RGB

MOTORES (asimetría del HATv3):
  * IZQUIERDO (Motor 1): 100% I2C en 0x60 -> PWM=ch8, IN1=ch10, IN2=ch9
  * DERECHO   (Motor 2): velocidad I2C ch13 (0x60); DIRECCIÓN por GPIO de la Pi
        IN1=GPIO13 (pin 33),  IN2=GPIO6 (pin 31)   [se fijan con pinctrl -> persistente]

ENCODERS (Hall, 1 canal, 135 ticks/vuelta, van directo a GPIO de la Pi):
  * IZQUIERDO -> GPIO18 (pin 12)
  * DERECHO   -> GPIO19 (pin 35)
  - Se cuentan por flanco de subida con lgpio. El sentido (sumar/restar) se toma
    del último comando de motor (encoder de 1 canal no da sentido por sí mismo).

Uso:
  python3 duckie_motor.py scan
  python3 duckie_motor.py init
  python3 duckie_motor.py test    --motor 1 --speed 0.3 --dur 1
  python3 duckie_motor.py drive   --left 0.4 --right 0.4 --dur 1.5     # reporta ticks/distancia
  python3 duckie_motor.py monitor --dur 15                            # ticks/RPM en vivo (gira a mano o maneja)
  python3 duckie_motor.py stop
"""

import sys
import time
import math
import argparse
import subprocess
from smbus2 import SMBus

# ---------------- PCA9685 ----------------
MODE1, MODE2, PRESCALE = 0x00, 0x01, 0xFE
LED0_ON_L = 0x06
RESTART, AI, SLEEP, ALLCALL = 0x80, 0x20, 0x10, 0x01
OUTDRV = 0x04
OSC = 25_000_000.0
MOTOR_ADDR = 0x60


class PCA9685:
    def __init__(self, bus, addr=MOTOR_ADDR):
        self.bus, self.addr = bus, addr

    def w(self, reg, val): self.bus.write_byte_data(self.addr, reg, val & 0xFF)
    def r(self, reg):      return self.bus.read_byte_data(self.addr, reg)

    def init(self, freq_hz=1600):
        self.w(MODE2, OUTDRV)
        self.w(MODE1, ALLCALL)
        time.sleep(0.005)
        self.w(MODE1, self.r(MODE1) & ~SLEEP)
        time.sleep(0.005)
        self.set_freq(freq_hz)
        self.all_channels_off()

    def set_freq(self, freq_hz):
        prescale = max(3, min(255, int(round(OSC / (4096.0 * freq_hz)) - 1)))
        old = self.r(MODE1)
        self.w(MODE1, (old & 0x7F) | SLEEP)
        self.w(PRESCALE, prescale)
        self.w(MODE1, old)
        time.sleep(0.005)
        self.w(MODE1, old | RESTART | AI)

    def set_pwm(self, ch, on, off):
        base = LED0_ON_L + 4 * ch
        data = [on & 0xFF, (on >> 8) & 0xFF, off & 0xFF, (off >> 8) & 0xFF]
        try:
            self.bus.write_i2c_block_data(self.addr, base, data)
        except OSError:
            # glitch de I2C (EREMOTEIO por ruido de motores): un reintento.
            # Si vuelve a fallar, propaga y lo maneja la capa superior.
            self.bus.write_i2c_block_data(self.addr, base, data)

    def set_duty(self, ch, duty):
        duty = max(0.0, min(1.0, duty))
        self.set_pwm(ch, 0, int(round(duty * 4095)))

    def channel_high(self, ch): self.set_pwm(ch, 4096, 0)
    def channel_low(self,  ch): self.set_pwm(ch, 0, 4096)

    def all_channels_off(self):
        for ch in range(16):
            self.set_pwm(ch, 0, 0)


# ---------------- GPIO dirección motor derecho ----------------
R_IN1_GPIO = 13   # pin 33 -> B-IN-1
R_IN2_GPIO = 6    # pin 31 -> B-IN-2


def gpio_drive(bcm, level):
    # timeout: un pinctrl colgado no debe poder trabar la ruta de control/parada
    try:
        subprocess.run(["pinctrl", "set", str(bcm), "op", "dh" if level else "dl"],
                       check=False, timeout=1.0)
    except Exception:
        pass


# ---------------- Motores ----------------
class LeftMotor:
    PWM, IN1, IN2 = 8, 10, 9

    def __init__(self, pca): self.pca = pca

    def run(self, speed):
        speed = max(-1.0, min(1.0, speed))
        if speed > 0:   self.pca.channel_high(self.IN1); self.pca.channel_low(self.IN2)
        elif speed < 0: self.pca.channel_low(self.IN1);  self.pca.channel_high(self.IN2)
        else:           self.pca.channel_low(self.IN1);  self.pca.channel_low(self.IN2)
        self.pca.set_duty(self.PWM, abs(speed))

    def stop(self):
        self.pca.set_duty(self.PWM, 0.0)
        self.pca.channel_low(self.IN1)
        self.pca.channel_low(self.IN2)


class RightMotor:
    PWM = 13

    def __init__(self, pca):
        self.pca = pca
        self._dir = None          # caché: evita escribir GPIO en cada comando

    def set_dir(self, d):         # SOLO GPIO (pinctrl) — independiente del bus I2C
        if d == self._dir:
            return
        if d > 0:   gpio_drive(R_IN1_GPIO, 1); gpio_drive(R_IN2_GPIO, 0)
        elif d < 0: gpio_drive(R_IN1_GPIO, 0); gpio_drive(R_IN2_GPIO, 1)
        else:       gpio_drive(R_IN1_GPIO, 0); gpio_drive(R_IN2_GPIO, 0)
        self._dir = d

    def set_speed(self, duty):    # SOLO I2C (PWM ch13). duty 0 -> motor detenido
        self.pca.set_duty(self.PWM, duty)

    def run(self, speed):
        speed = max(-1.0, min(1.0, speed))
        self.set_dir(1 if speed > 0 else (-1 if speed < 0 else 0))
        self.set_speed(abs(speed))

    def stop(self):
        self.set_speed(0.0)       # I2C primero: PWM=0 detiene el motor aunque el GPIO tarde
        self._dir = None
        gpio_drive(R_IN1_GPIO, 0)
        gpio_drive(R_IN2_GPIO, 0)


def make_motor(pca, mid):
    return LeftMotor(pca) if mid == 1 else RightMotor(pca)


# ---------------- Encoders ----------------
ENC_LEFT_GPIO = 18    # pin 12
ENC_RIGHT_GPIO = 19   # pin 35
ENC_RESOLUTION = 135  # ticks por vuelta
WHEEL_DIAMETER_M = 0.066   # diámetro rueda DB21M (aprox); ajusta si mides distinto
BASELINE_M = 0.10          # separación entre ruedas (track width) DB21M (aprox)


class Encoders:
    """Conteo de ticks por flanco de subida con lgpio. Sentido = último comando."""
    def __init__(self, wheel_diameter=WHEEL_DIAMETER_M):
        import lgpio
        self.lg = lgpio
        self.wheel_diameter = wheel_diameter   # m; calibrable (default = constante física)
        self.h = lgpio.gpiochip_open(0)
        self.ticks = {"left": 0, "right": 0}
        self.direction = {"left": 1, "right": 1}
        self._cbs = []
        for side, g in (("left", ENC_LEFT_GPIO), ("right", ENC_RIGHT_GPIO)):
            lgpio.gpio_claim_alert(self.h, g, lgpio.RISING_EDGE, lgpio.SET_PULL_DOWN)
            self._cbs.append(lgpio.callback(self.h, g, lgpio.RISING_EDGE,
                                            self._mk(side)))

    def _mk(self, side):
        def _cb(chip, gpio, level, tick):
            self.ticks[side] += self.direction[side]
        return _cb

    def set_direction(self, side, speed):
        self.direction[side] = 1 if speed >= 0 else -1

    def revolutions(self, side):
        return self.ticks[side] / ENC_RESOLUTION

    def distance_m(self, side):
        return self.revolutions(side) * math.pi * self.wheel_diameter

    def reset(self):
        self.ticks["left"] = 0
        self.ticks["right"] = 0

    def close(self):
        for c in self._cbs:
            try: c.cancel()
            except Exception: pass
        try: self.lg.gpiochip_close(self.h)
        except Exception: pass


# ---------------- CLI ----------------
def cmd_scan(busn):
    print(subprocess.run(["i2cdetect", "-y", str(busn)],
                         capture_output=True, text=True).stdout)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["scan", "init", "test", "drive", "monitor", "stop"])
    ap.add_argument("--bus", type=int, default=1)
    ap.add_argument("--addr", type=lambda x: int(x, 0), default=MOTOR_ADDR)
    ap.add_argument("--freq", type=float, default=1600.0)
    ap.add_argument("--motor", type=int, default=1, choices=[1, 2])
    ap.add_argument("--speed", type=float, default=0.3)
    ap.add_argument("--left", type=float, default=0.0)
    ap.add_argument("--right", type=float, default=0.0)
    ap.add_argument("--dur", type=float, default=1.0)
    a = ap.parse_args()

    if a.cmd == "scan":
        cmd_scan(a.bus); return

    if a.cmd == "monitor":
        enc = Encoders()
        print("Monitor de encoders (GPIO18=izq, GPIO19=der). "
              "Gira las ruedas a mano o maneja en otra terminal. Ctrl-C para salir.")
        t0 = time.time(); last = dict(enc.ticks); lt = t0
        try:
            while time.time() - t0 < a.dur:
                time.sleep(0.5)
                now = time.time(); dt = now - lt; lt = now
                rpmL = (enc.ticks["left"]  - last["left"])  / ENC_RESOLUTION / dt * 60
                rpmR = (enc.ticks["right"] - last["right"]) / ENC_RESOLUTION / dt * 60
                last = dict(enc.ticks)
                print("  izq: %6d ticks (%.2f m, %5.0f rpm) | der: %6d ticks (%.2f m, %5.0f rpm)"
                      % (enc.ticks["left"], enc.distance_m("left"), rpmL,
                         enc.ticks["right"], enc.distance_m("right"), rpmR))
        except KeyboardInterrupt:
            pass
        finally:
            enc.close()
        return

    with SMBus(a.bus) as bus:
        pca = PCA9685(bus, a.addr)

        if a.cmd == "stop":
            pca.init(a.freq)
            RightMotor(pca).stop()
            print("Motores detenidos.")
            return

        pca.init(a.freq)

        if a.cmd == "init":
            print(f"PCA9685 @ {hex(a.addr)} init OK. "
                  f"MODE1={hex(pca.r(MODE1))} PRESCALE={hex(pca.r(PRESCALE))}")
            return

        if a.cmd == "test":
            m = make_motor(pca, a.motor)
            lado = "IZQUIERDO" if a.motor == 1 else "DERECHO"
            enc = Encoders()
            side = "left" if a.motor == 1 else "right"
            enc.set_direction(side, a.speed)
            t0_ticks = enc.ticks[side]
            print(f"Motor {a.motor} ({lado}) -> speed={a.speed} por {a.dur}s")
            m.run(a.speed); time.sleep(a.dur); m.stop()
            time.sleep(0.1)
            d = enc.ticks[side] - t0_ticks
            print(f"  encoder {side}: {d:+d} ticks  ({d/ENC_RESOLUTION:.2f} vueltas, "
                  f"{d/ENC_RESOLUTION*math.pi*WHEEL_DIAMETER_M:.3f} m)")
            enc.close()

        elif a.cmd == "drive":
            ml, mr = LeftMotor(pca), RightMotor(pca)
            enc = Encoders()
            enc.set_direction("left", a.left)
            enc.set_direction("right", a.right)
            t0 = dict(enc.ticks)
            print(f"left={a.left} right={a.right} por {a.dur}s")
            ml.run(a.left); mr.run(a.right)
            time.sleep(a.dur)
            ml.stop(); mr.stop()
            time.sleep(0.1)
            dL = enc.ticks["left"] - t0["left"]
            dR = enc.ticks["right"] - t0["right"]
            print(f"  izq: {dL:+d} ticks ({dL/ENC_RESOLUTION*math.pi*WHEEL_DIAMETER_M:.3f} m) | "
                  f"der: {dR:+d} ticks ({dR/ENC_RESOLUTION*math.pi*WHEEL_DIAMETER_M:.3f} m)")
            enc.close()


if __name__ == "__main__":
    main()
