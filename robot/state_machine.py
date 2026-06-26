#!/usr/bin/env python3
"""
Máquina de estados del seguidor (Phase 3). Porta el despacho de image_callback
del sistema Jetson que funcionaba, en versión de lazo síncrono (sin ROS).

Estados:
    FOLLOW_LINE -> seguir la línea amarilla con PID. Si hay línea roja de
                   intersección (por encima del umbral de parada) -> STOP_AT_RED.
    STOP_AT_RED -> quieto STOP_DURATION s; luego consume la acción de la ruta -> TURNING.
    TURNING     -> comanda (speed, omega) del giro hasta re-detectar amarillo
                   (tras lockout) o agotar timeout -> FOLLOW_LINE (resetea PID).

Tras un giro hay un cooldown (frames) que ignora el rojo, para no re-disparar
con la misma línea de intersección. El reset del PID al reanudar evita el golpe
por el integral acumulado y el dt grande de la pausa.

update() devuelve (v, omega, det, info):
  - v, omega: comando de coche (lo convierte main con la cinemática).
  - det: YellowDetection en FOLLOW_LINE (para overlay), None en stop/giro.
  - info: dict con estado y métricas para telemetría/overlay.
"""
import enum
import math
import threading

from config import config
from robot.maneuver import ManeuverController


class State(enum.Enum):
    FOLLOW_LINE = "FOLLOW_LINE"
    STOP_AT_RED = "STOP_AT_RED"
    TURNING = "TURNING"
    QR_ACTION = "QR_ACTION"
    AT_BASE = "AT_BASE"          # Desafío 1: detenido en la base "I" tras retornar


class LineFollowerSM:
    def __init__(self, vision, pid, kinematics, route_manager, turn_controller,
                 enable_intersections=config.ENABLE_INTERSECTIONS,
                 v_nominal=config.V_NOMINAL,
                 return_route_path=config.RETURN_ROUTE):
        self.vision = vision
        self.pid = pid
        self.kin = kinematics           # disponible por si se necesita (no usado aquí)
        self.route = route_manager
        self.turn = turn_controller
        # Replay de maniobras por encoders (lazo cerrado): si hay JSON grabado
        # para la dirección se ejecuta esto; si no, cae al TurnController.
        self.maneuver = ManeuverController()
        self._use_maneuver = False
        self.enable_intersections = enable_intersections
        self.v_nominal = v_nominal
        self.return_route_path = return_route_path

        self.state = State.FOLLOW_LINE
        self.intersection_cooldown = 0
        self.stop_start_time = 0.0
        self.intersections_count = 0
        self.aligning = False
        self.align_start = 0.0
        # QR (lo fija el hilo QRWorker, lo consume el lazo en FOLLOW_LINE)
        self._qr_lock = threading.Lock()
        self._pending_qr = None
        self.qr_action = None
        self.qr_start = 0.0
        # Desafío 1: retorno a la base "I"
        self.returning = False          # siguiendo la ruta de retorno
        self._odom_reset_req = False    # pedir a main re-anclar odometría al llegar a base
        self._return_after_qr = False   # el QR de alerta en curso dispara el retorno
        self.base_hold = config.STOP_DURATION   # s de espera en la base (del QR de alerta)
        self.base_start = 0.0

    # ----------------- API principal -----------------
    def update(self, frame, dt, now, motors=None):
        if self.intersection_cooldown > 0:
            self.intersection_cooldown -= 1

        if self.state is State.QR_ACTION:
            return self._qr_action(now)
        if self.state is State.AT_BASE:
            return self._at_base(now)
        if self.state is State.STOP_AT_RED:
            return self._stop_at_red(now, frame, motors)
        if self.state is State.TURNING:
            return self._turning(frame, now, motors)
        return self._follow_line(frame, dt, now)

    # ----------------- estados -----------------
    def _follow_line(self, frame, dt, now):
        qr = self._take_qr()
        if qr is not None:
            if self._is_base_marker(qr):
                # Marcador físico de la base "I": solo cuenta si vamos de RETORNO.
                if self.returning:
                    self.base_start = now
                    self.state = State.AT_BASE
                    self.pid.reset()
                    # QR-00 es verdad de terreno: estamos EN la base. Re-ancla la
                    # odometría a (0,0,0) para que el greedy del próximo retorno no
                    # arrastre la deriva del encoder. (En loop cerrado se vuelve con
                    # el mismo rumbo de partida, así que poner theta=0 es válido.)
                    self._odom_reset_req = True
                    return 0.0, 0.0, None, {"state": self.state.value, "qr": qr,
                                            "base_start": now,
                                            "base_hold": round(self.base_hold, 1)}
                # si no estábamos retornando, se ignora el marcador y se sigue
            elif not self.returning:
                # QR normal/alerta: ejecutar acción de luces. Si trae
                # retornar_punto_partida, al terminar conmuta a la ruta de retorno.
                self.qr_action = qr
                self.qr_start = now
                self._return_after_qr = bool(qr.get("retornar_punto_partida"))
                self.state = State.QR_ACTION
                self.pid.reset()
                return 0.0, 0.0, None, {"state": self.state.value, "qr": qr}
            # si returning y NO es base: ignorar (ya vamos de vuelta; no re-disparar)

        info = {"state": self.state.value, "cooldown": self.intersection_cooldown}
        if self.enable_intersections and self.intersection_cooldown == 0:
            red_px = self.vision.measure_red_line(frame)
            r0, r1 = config.RED_ROI
            roi_area = max(1, int(frame.shape[1] * frame.shape[0] * (r1 - r0)))
            red_frac = red_px / roi_area
            info["red_px"] = red_px
            info["red_frac"] = round(red_frac, 3)
            # parar solo cuando el rojo cubre buena parte de la banda inferior
            if red_frac > config.RED_STOP_FRACTION:
                self._start_stop(now)
                info["state"] = self.state.value
                return 0.0, 0.0, None, info

        det = self.vision.detect(frame)
        if det.found:
            omega = self.pid.update(det, dt)
            v = self._adaptive_v()
            info["curviness"] = round(self.pid.curviness, 2)
            return v, omega, det, info
        self.pid.reset()
        return 0.0, 0.0, det, info

    def _adaptive_v(self):
        """Baja la velocidad en curvas: recta -> v_nominal, curva cerrada -> V_CURVE_MIN."""
        if not config.ADAPTIVE_SPEED:
            return self.v_nominal
        vmax = self.v_nominal
        vmin = min(config.V_CURVE_MIN, vmax)
        return vmax - (vmax - vmin) * self.pid.curviness

    def _start_stop(self, now):
        self.state = State.STOP_AT_RED
        self.stop_start_time = now
        self.align_start = now
        self.aligning = config.RED_ALIGN
        self.intersections_count += 1

    def take_odom_reset(self):
        """main lo consume: True una vez al confirmar la base -> mb.reset() re-ancla."""
        r, self._odom_reset_req = self._odom_reset_req, False
        return r

    def _odom_turn_toward_base(self, motors):
        """Retorno por odometría: giro que mejor apunta a la base (origen 0,0).
        Compara el rumbo deseado atan2(-y,-x) con el rumbo actual theta; el error
        angular -> left/straight/right. Devuelve None si no hay odometría (cae a
        la ruta fija). QR-00 sigue siendo el freno EXACTO (corrige la deriva)."""
        odom = motors.get("odom") if isinstance(motors, dict) else None
        if not odom:
            return None
        try:
            x, y = float(odom["x"]), float(odom["y"])
            th = math.radians(float(odom["theta_deg"]))
        except (KeyError, TypeError, ValueError):
            return None
        if math.hypot(x, y) < 0.1:                        # prácticamente en la base -> recto
            return "straight"                              # (QR-00 frena; no gires en el origen)
        bearing = math.atan2(-y, -x)                      # rumbo hacia el origen (base)
        err = math.atan2(math.sin(bearing - th), math.cos(bearing - th))  # a [-pi, pi]
        tol = math.radians(config.RETURN_ODOM_TURN_DEG)
        if err > tol:
            return "left"                                  # base a la izq (omega + = CCW)
        if err < -tol:
            return "right"
        return "straight"

    def _stop_at_red(self, now, frame, motors=None):
        self._take_qr()   # descarta QRs leídos en plena intersección (posición de
                          # ruta ambigua); el worker los re-escanea ya en FOLLOW_LINE
        info = {"state": self.state.value,
                "intersections": self.intersections_count}
        # Fase 1: enderezar (square-up) frente a la línea roja -> robot perpendicular
        if self.aligning:
            tilt = self.vision.measure_red_tilt(frame)
            info["red_tilt"] = round(tilt, 3) if tilt is not None else None
            if (tilt is None or abs(tilt) < config.RED_ALIGN_TOL
                    or now - self.align_start > config.RED_ALIGN_TIMEOUT):
                self.aligning = False
                self.stop_start_time = now            # arranca la espera tras enderezar
                return 0.0, 0.0, None, info
            omega = config.RED_ALIGN_SIGN * config.RED_ALIGN_OMEGA * \
                max(-1.0, min(1.0, tilt / (3.0 * config.RED_ALIGN_TOL)))
            info["state"] = "ALIGN_RED"
            return 0.0, omega, None, info             # rota en el sitio (v=0)
        # Fase 2: espera temporizada
        if now - self.stop_start_time < config.STOP_DURATION:
            return 0.0, 0.0, None, info

        action = None
        if self.returning and config.RETURN_USE_ODOMETRY:
            greedy = self._odom_turn_toward_base(motors)   # left/straight/right o None
            if greedy is not None:
                planned = self.route.get_next_action()     # giro mapeado por el equipo
                if planned is not None:
                    self.route.advance()
                # SOLO maniobras seguras: recto (siempre cruza la intersección) o el
                # giro mapeado en retorno_base.json. La odometría DECIDE entre esas
                # dos; nunca inventa un giro hacia una salida que quizá no existe
                # -> no se sale de la pista en un cruce sin esa salida.
                allowed = {"straight"}
                if planned in ("left", "right"):
                    allowed.add(planned)
                action = greedy if greedy in allowed else "straight"
                info["odom_pref"] = greedy      # lo que pedía la odometría
                info["odom_turn"] = action      # lo que se ejecuta (acotado)
        if action is None:               # ruta fija (inspección, o retorno sin odom)
            action = self.route.get_next_action()
            if action is None:
                action = "straight"      # ruta completada -> cruzar de frente
            else:
                self.route.advance()
        if not self.turn.valid(action):
            action = "straight"
        # Si hay maniobra grabada para esta dirección y tenemos encoders ->
        # replay en lazo cerrado; si no, arco abierto por tiempo (fallback SEGURO).
        if motors is not None and self.maneuver.available(action):
            self.maneuver.start(action, motors, now)
            self._use_maneuver = True
        else:
            self.turn.start(action, now)
            self._use_maneuver = False
        self.state = State.TURNING
        info["state"] = self.state.value
        info["action"] = action
        return 0.0, 0.0, None, info       # este frame sigue quieto; el giro arranca al siguiente

    def _turning(self, frame, now, motors=None):
        self._take_qr()   # idem _stop_at_red: no actuar QRs leídos a mitad del giro

        # Replay en lazo cerrado por encoders: el duty va por info["duty"] (lo
        # aplica main.py SALTÁNDOSE la cinemática); aquí v=omega=0.
        if self._use_maneuver and motors is not None:
            done, u_l, u_r, reason = self.maneuver.step(motors, now)
            info = {"state": self.state.value, "action": self.maneuver.action,
                    "maneuver": self.maneuver.name_for(self.maneuver.action),
                    "duty": (u_l, u_r)}
            if done:
                self._finish_turn()
                info["state"] = self.state.value
                info["finish_reason"] = reason
                info["duty"] = (0.0, 0.0)
            return 0.0, 0.0, None, info

        yellow_px = self.vision.measure_yellow_for_turn(frame)
        done, speed, omega, reason = self.turn.step(yellow_px, now)
        info = {"state": self.state.value, "action": self.turn.action,
                "turn_frame": self.turn.frame, "yellow_px": yellow_px,
                "turn_elapsed": round(self.turn.elapsed, 2)}
        if done:
            self._finish_turn()
            info["state"] = self.state.value
            info["finish_reason"] = reason
            return 0.0, 0.0, None, info
        return speed, omega, None, info

    def _finish_turn(self):
        # la acción puede venir del replay (maniobra) o del arco abierto
        action = self.maneuver.action if self._use_maneuver else self.turn.action
        cooldown = config.COOLDOWN_DURATION
        if action == "left":
            cooldown = int(cooldown * 1.5)
        self.intersection_cooldown = int(cooldown)
        self.pid.reset()
        self.state = State.FOLLOW_LINE

    # ----------------- QR -----------------
    def trigger_qr(self, action):
        """Lo llama el hilo QRWorker al detectar un QR válido nuevo."""
        with self._qr_lock:
            self._pending_qr = action

    def _take_qr(self):
        with self._qr_lock:
            qr, self._pending_qr = self._pending_qr, None
            return qr

    def _qr_action(self, now):
        a = self.qr_action or {}
        elapsed = now - self.qr_start
        reps = int(a.get("repeticiones", 1) or 1)
        blink_hold = reps * config.QR_BLINK_PERIOD + 0.2
        # QR de alerta (retorno): en el punto de alerta SOLO se parpadea; los
        # 'tiempo_detencion' s se esperan en la base. QR normal: parar ese tiempo.
        if self._return_after_qr:
            hold = blink_hold
        else:
            hold = max(float(a.get("tiempo_detencion", 5)), blink_hold)
        info = {"state": self.state.value, "qr": a, "qr_start": self.qr_start,
                "qr_elapsed": round(elapsed, 1), "qr_hold": round(hold, 1)}
        if elapsed < hold:
            return 0.0, 0.0, None, info        # quieto, ejecutando la acción de luces (N parpadeos)
        # terminó: reanudar seguimiento (sin re-disparar rojo de inmediato)
        self.intersection_cooldown = config.COOLDOWN_DURATION
        self.pid.reset()
        if self._return_after_qr:
            # Desafío 1: conmutar a la ruta de retorno; esperar tiempo_detencion EN la base.
            self.base_hold = float(a.get("tiempo_detencion", config.STOP_DURATION))
            self.route.push_and_load(self.return_route_path)
            self.returning = True
            self._return_after_qr = False
            info["returning"] = True
        self.qr_action = None
        self.state = State.FOLLOW_LINE
        info["state"] = self.state.value
        return 0.0, 0.0, None, info

    def _at_base(self, now):
        elapsed = now - self.base_start
        info = {"state": self.state.value, "returning": self.returning,
                "base_elapsed": round(elapsed, 1), "base_hold": round(self.base_hold, 1)}
        if elapsed < self.base_hold:
            return 0.0, 0.0, None, info        # detenido en la base "I"
        # espera cumplida: restaurar la ruta de inspección donde quedó y reanudar
        self.route.pop()
        self.returning = False
        self.intersection_cooldown = config.COOLDOWN_DURATION
        self.pid.reset()
        self.state = State.FOLLOW_LINE
        info["state"] = self.state.value
        return 0.0, 0.0, None, info

    def _is_base_marker(self, qr):
        """¿Es el QR físico de la base 'I'? (nombre_punto='I' o accion de base)."""
        qid = str(qr.get("qr_id") or qr.get("id") or "").strip().upper()
        nombre = str(qr.get("nombre_punto") or "").strip().lower()
        accion = str(qr.get("accion") or "").strip().lower()
        return (qid in config.QR_BASE_IDS or nombre == config.QR_BASE_NOMBRE
                or "base" in nombre or accion in config.QR_BASE_ACCIONES)
