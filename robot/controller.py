#!/usr/bin/env python3
"""
Controlador PID de seguimiento de línea.

Porta VERBATIM la lógica del método pid() del sistema Jetson que funcionaba
(packages/lane_follow/scripts/lane_follow.py):

    target_x = x + size_ratio * (y + h/2)         # punto de lookahead
    diff     = (target_x - center_x) * pixel_scale  # error cross-track normalizado
    P = Kp*diff ;  I = Ki*∫diff dt ;  D = Kd*ddiff/dt
    omega = -(P + I + D)

reset() limpia el integral y prev_diff: se llama en cada transición de estado
(parada en rojo, giro, acción QR) para evitar windup y el "golpe" de un dt
gigante al reanudar — igual que en el sistema original.
"""
from config import config


class PIDController:
    def __init__(self, kp=config.KP, ki=config.KI, kd=config.KD,
                 size_ratio=config.SIZE_RATIO, pixel_scale=config.PIXEL_SCALE,
                 omega_max=config.OMEGA_MAX):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.size_ratio = size_ratio
        self.pixel_scale = pixel_scale
        self.omega_max = omega_max
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_diff = 0.0
        self.last_terms = (0.0, 0.0, 0.0)
        self.last_diff = 0.0
        self.curviness = 0.0

    def error_from_detection(self, det):
        """error cross-track normalizado (diff). El setpoint se corre LANE_OFFSET_PX
        a la izquierda del centro -> el robot circula a la derecha de la línea
        (carril derecho)."""
        y_arg = det.y + det.h / 2.0                 # 'American driver mode'
        target_x = det.x + self.size_ratio * y_arg
        goal = det.center_x - config.LANE_OFFSET_PX
        return (target_x - goal) * self.pixel_scale

    def update(self, det, dt):
        """Devuelve omega (rad/s). dt en segundos. Aplica ganancias curva-aware."""
        diff = self.error_from_detection(det)

        # curviness desde el RATE de barrido de la línea (Δerror/dt). El offset de
        # carril es constante -> se cancela en la diferencia -> 0 en recta aunque
        # circule a la derecha; sube solo en curva real. EMA para suavizar.
        rate = abs(diff - self.prev_diff) / dt if dt > 0 else 0.0
        raw = min(1.0, rate / config.CURVE_RATE)
        a = config.CURVINESS_EMA
        self.curviness = a * raw + (1.0 - a) * self.curviness
        c = self.curviness if config.CURVE_GAINS else 0.0
        kp = self.kp * (1.0 + (config.KP_CURVE_MULT - 1.0) * c)
        kd = self.kd * (1.0 + (config.KD_CURVE_MULT - 1.0) * c)
        ki = self.ki * (1.0 + (config.KI_CURVE_MULT - 1.0) * c)

        p_term = kp * diff
        # Anti-windup: integra, pero NO dejes que el integral crezca más allá de
        # lo que por sí solo satura omega. Sin esto, con el robot quieto (banco,
        # DESARMADO, SIM) o en curva larga el integral se dispara monotónicamente
        # y omega se "clava" en ±OMEGA_MAX sin responder a la línea (el volante
        # pegado en -8.00). Clamp -> al cambiar el signo del error, el integral
        # se descarga en pocos frames en vez de en cientos.
        self.integral += diff * dt
        if ki != 0.0:
            i_clamp = self.omega_max / abs(ki)
            self.integral = max(-i_clamp, min(i_clamp, self.integral))
        i_term = ki * self.integral
        d_term = kd * (diff - self.prev_diff) / dt if dt > 0 else 0.0

        omega = -(p_term + i_term + d_term)
        omega = max(-self.omega_max, min(self.omega_max, omega))

        self.prev_diff = diff
        self.last_terms = (p_term, i_term, d_term)
        self.last_diff = diff
        return omega


def _demo():
    """Self-check del anti-windup. Correr: python3 -m robot.controller"""
    class _Det:                       # error_from_detection solo usa x, y, h, center_x
        def __init__(self, x, y, h, center_x=320):
            self.x, self.y, self.h, self.center_x = x, y, h, center_x

    pid = PIDController()
    dt = 1.0 / 30.0
    right = _Det(x=300, y=200, h=100)     # error grande y CONSTANTE (línea fija, robot quieto)
    for _ in range(1000):
        pid.update(right, dt)
    i_clamp = pid.omega_max / abs(pid.ki)
    assert abs(pid.integral) <= i_clamp + 1e-6, \
        f"integral se disparó: {pid.integral} > {i_clamp} (anti-windup roto)"

    left = _Det(x=0, y=0, h=0)             # el error cambia de signo (línea al otro lado)
    recovered = None
    for k in range(1, 200):
        omega = pid.update(left, dt)
        if omega > 0.0:                    # gira al otro lado -> ya no está pegado
            recovered = k
            break
    assert recovered is not None, "omega quedó pegado en saturación tras invertir el error"
    print(f"OK anti-windup: |integral|<= {i_clamp:.0f}, recupera signo en {recovered} frames")


if __name__ == "__main__":
    _demo()
