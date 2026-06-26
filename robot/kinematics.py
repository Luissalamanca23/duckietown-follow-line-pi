#!/usr/bin/env python3
"""
Cinemática inversa: comando de coche (v, omega) -> duty de ruedas (u_l, u_r) en [-1, 1].

Porta la fórmula PROBADA del kinematics_node de Duckietown (dts), cuyas
constantes viven en config/kinematics.yaml. La salida es exactamente el rango
[-1, 1] que esperan LeftMotor.run / RightMotor.run de duckie_motor.py.

    omega_r = (v + 0.5 * omega * baseline) / radius      # vel. angular rueda (rad/s)
    omega_l = (v - 0.5 * omega * baseline) / radius
    u_r = omega_r * (gain + trim) / k                    # duty normalizado
    u_l = omega_l * (gain - trim) / k
    clamp a [-limit, +limit]

'trim' corrige la asimetría izquierda/derecha del HAT (izq I2C puro vs der
híbrido). 'gain' escala la velocidad global, 'k' la escala de duty. Se calibran
con tools/calibrate_duty.py.
"""
from config import config


class Kinematics:
    def __init__(self, params=None):
        p = params or config.load_kinematics()
        self.baseline = p["baseline"]
        self.radius = p["radius"]
        self.gain = p["gain"]
        self.trim = p["trim"]
        self.k = p["k"]
        self.limit = p["limit"]
        # tope adicional de seguridad para bring-up (no superar MAX_DUTY)
        self.max_duty = min(self.limit, config.MAX_DUTY)

    def vw_to_duty(self, v, omega):
        """(v [m/s], omega [rad/s]) -> (u_l, u_r) en [-max_duty, max_duty]."""
        k_r_inv = (self.gain + self.trim) / self.k
        k_l_inv = (self.gain - self.trim) / self.k
        omega_r = (v + 0.5 * omega * self.baseline) / self.radius
        omega_l = (v - 0.5 * omega * self.baseline) / self.radius
        u_r = omega_r * k_r_inv
        u_l = omega_l * k_l_inv
        return self._clamp(u_l), self._clamp(u_r)

    def _clamp(self, u):
        return max(-self.max_duty, min(self.max_duty, u))
