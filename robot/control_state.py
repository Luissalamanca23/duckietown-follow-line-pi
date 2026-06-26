#!/usr/bin/env python3
"""
Estado de control compartido entre el lazo del seguidor (main.py) y la web (webapp.py).

Thread-safe. La web fija comandos (armar/desarmar, modo SIM/REAL, velocidad, ruta,
HSV, reset, paro) y el lazo los consume; el lazo publica frame + telemetría y la web
los lee. Así la web nunca toca el hardware directamente: solo deja "intenciones".
"""
import threading


class ControlState:
    def __init__(self, speed, mode="sim"):
        self._lock = threading.Lock()
        # --- comandos (web -> lazo) ---
        self.armed = False            # ¿mover motores?
        self.mode = mode              # "sim" (sin motores) | "real"
        self.estop = False            # paro de emergencia
        self.speed = float(speed)     # velocidad lineal v
        self._pending_route = None    # nueva lista de comandos de ruta, o None
        self._pending_hsv = None      # (lower, upper) nuevos del AMARILLO, o None
        self._pending_hsv_red = None  # (l1, u1, l2, u2) nuevos del ROJO, o None
        self._reset_req = False        # pedido de reset de odometría
        self.manual = False           # control manual (WASD/flechas) activo
        self.manual_cmd = (0.0, 0.0)  # (left, right) duty del control manual
        # --- publicación (lazo -> web) ---
        self.frame = None
        self.det = None
        self.info = {}
        self.v = self.omega = 0.0
        self.u_l = self.u_r = 0.0
        self.dt = 0.0
        self.motors = None            # dict de MotorBridge.state() o None
        self.hsv = None               # (lower, upper) vigentes

    # ---------------- comandos desde la web ----------------
    def start(self):
        with self._lock:
            self.estop = False
            self.armed = True

    def stop(self):
        with self._lock:
            self.armed = False

    def set_estop(self):
        with self._lock:
            self.estop = True
            self.armed = False

    def clear_estop(self):
        with self._lock:
            self.estop = False

    def set_mode(self, m):
        if m in ("sim", "real"):
            with self._lock:
                self.mode = m
                if m == "sim":
                    self.armed = False   # cambiar a SIM siempre desarma

    def set_speed(self, v):
        try:
            v = float(v)
        except (TypeError, ValueError):
            return
        with self._lock:
            self.speed = max(0.0, min(1.0, v))

    def request_route(self, cmds):
        with self._lock:
            self._pending_route = list(cmds)

    def request_hsv(self, lower, upper):
        with self._lock:
            self._pending_hsv = (tuple(lower), tuple(upper))

    def request_hsv_red(self, l1, u1, l2, u2):
        with self._lock:
            self._pending_hsv_red = (tuple(l1), tuple(u1), tuple(l2), tuple(u2))

    def request_reset(self):
        with self._lock:
            self._reset_req = True

    def set_manual(self, on):
        with self._lock:
            self.manual = bool(on)
            if not self.manual:
                self.manual_cmd = (0.0, 0.0)

    def set_manual_cmd(self, left, right):
        def cl(x):
            try:
                return max(-1.0, min(1.0, float(x)))
            except (TypeError, ValueError):
                return 0.0
        with self._lock:
            self.manual_cmd = (cl(left), cl(right))

    def manual_state(self):
        """(activo_efectivo, left, right): manual solo mueve en modo REAL y sin paro."""
        with self._lock:
            active = self.manual and not self.estop and self.mode == "real"
            return active, self.manual_cmd[0], self.manual_cmd[1]

    # ---------------- consumo desde el lazo ----------------
    def take_route(self):
        with self._lock:
            r, self._pending_route = self._pending_route, None
            return r

    def take_hsv(self):
        with self._lock:
            h, self._pending_hsv = self._pending_hsv, None
            return h

    def take_hsv_red(self):
        with self._lock:
            r, self._pending_hsv_red = self._pending_hsv_red, None
            return r

    def take_reset(self):
        with self._lock:
            r, self._reset_req = self._reset_req, False
            return r

    def drive_gate(self):
        """(armed_efectivo, mode): el lazo decide si mover motores."""
        with self._lock:
            return (self.armed and not self.estop and self.mode == "real"), self.mode

    def speed_now(self):
        with self._lock:
            return self.speed

    # ---------------- publicación desde el lazo ----------------
    def publish(self, frame, det, info, v, omega, u_l, u_r, dt, motors, hsv):
        with self._lock:
            self.frame = frame
            self.det = det
            self.info = info or {}
            self.v, self.omega = v, omega
            self.u_l, self.u_r = u_l, u_r
            self.dt = dt
            self.motors = motors
            self.hsv = hsv

    def snapshot(self):
        with self._lock:
            return {
                "frame": self.frame, "det": self.det, "info": self.info,
                "v": self.v, "omega": self.omega, "u_l": self.u_l, "u_r": self.u_r,
                "dt": self.dt, "motors": self.motors, "hsv": self.hsv,
                "armed": self.armed, "mode": self.mode, "estop": self.estop,
                "speed": self.speed, "manual": self.manual,
            }
