#!/usr/bin/env python3
"""
Maniobra de intersección por DEMOSTRACIÓN (encoders), en LAZO CERRADO a distancia.

Hogar de la lógica de replay validada (originalmente en tools/record_replay.py):
conduces el cruce con teleop, se graba cuánto avanzó CADA rueda (ΔsL, ΔsR), y al
reproducir se conduce en lazo cerrado sobre los encoders hasta alcanzar esas mismas
distancias por rueda PRESERVANDO LA RAZÓN -> reproduce la FORMA del arco, no solo el
punto final.

`ManeuverController` ofrece la MISMA interfaz que TurnController para la máquina de
estados: si existe un JSON grabado para la dirección elegida, se ejecuta este replay
(closed-loop); si no, el caller cae al TurnController (arco abierto por tiempo).

Las maniobras viven en config/maneuvers/<nombre>.json con esquema
{"name","dsL","dsR","pose":{x,y,theta_deg},"speed"}. tools/record_replay.py importa de
aquí (record/replay/--selftest); este módulo NO depende del tool.
"""
import os
import time

from config import config

MANEUVERS_DIR = os.path.join(os.path.dirname(config.KINEMATICS_YAML), "maneuvers")

CTRL_HZ = 30.0                 # ritmo del lazo de teleop / replay
TOL_M = 0.005                  # tolerancia de llegada por rueda (m)
KP = 4.0                       # ganancia P sobre distancia restante (duty por metro)
MIN_DUTY = 0.10                # duty mínimo para vencer el deadband del motor
REPLAY_TIMEOUT_S = 8.0         # corte de seguridad por corrida


# ----------------- controlador de replay (lógica pura, testeable sin hardware) -----------------
def _reached(target, measured, tol):
    """Llegada DIRECCIONAL: monótona, nunca ordena retroceder (evita oscilar)."""
    return measured >= target - tol if target >= 0 else measured <= target + tol


def replay_step(tL, tR, mL, mR, max_duty, tol=TOL_M, kp=KP):
    """(uL, uR, done): lleva cada rueda a su distancia objetivo PRESERVANDO LA RAZÓN.

    La rueda con más restante va a 'base'; la otra a base·(restante/restante_máx).
    Así uL/uR = ΔsL_rest/ΔsR_rest se mantiene -> curvatura constante = arco limpio
    que reproduce la FORMA del giro, no solo el punto final (si ambas saturaran por
    igual el camino saldría recto + pivote = giro más abierto).
    """
    doneL = _reached(tL, mL, tol)
    doneR = _reached(tR, mR, tol)
    if doneL and doneR:
        return 0.0, 0.0, True
    eL = 0.0 if doneL else (tL - mL)
    eR = 0.0 if doneR else (tR - mR)
    emax = max(abs(eL), abs(eR))
    if emax <= 0.0:
        return 0.0, 0.0, True
    base = min(max_duty, max(MIN_DUTY, kp * emax))   # velocidad de la rueda líder
    uL = 0.0 if doneL else base * (eL / emax)
    uR = 0.0 if doneR else base * (eR / emax)
    # ponytail: la rueda interior puede caer bajo el deadband en giros muy cerrados
    # (razón ~0); aceptable para el spike, subir piso por-rueda si hiciera falta.
    return uL, uR, False


# ----------------- persistencia -----------------
def _path(name):
    return os.path.join(MANEUVERS_DIR, name + ".json")


def load_maneuver(name):
    import json
    with open(_path(name)) as f:
        return json.load(f)


# ----------------- controlador para la máquina de estados -----------------
class ManeuverController:
    """Réplica del rol de TurnController, pero en LAZO CERRADO a distancia.

    Interfaz usada por LineFollowerSM:
      available(action) -> ¿hay JSON grabado para esta dirección?
      start(action, motors, now) -> fija objetivos y offset de encoders.
      step(motors, now) -> (done, u_l, u_r, reason): duty por rueda a comandar.
    """
    # action de la ruta -> stem del archivo en config/maneuvers/
    _NAMES = {"left": "giro_izquierda", "right": "giro_derecha", "straight": "giro_recto"}

    def __init__(self):
        self.action = "straight"
        self.tL = 0.0
        self.tR = 0.0
        self._off = (0.0, 0.0)
        self.start_t = 0.0

    def name_for(self, action):
        return self._NAMES.get(action, action)

    def available(self, action):
        return os.path.exists(_path(self.name_for(action)))

    def start(self, action, motors, now):
        m = load_maneuver(self.name_for(action))
        self.action = action
        self.tL = m["dsL"]
        self.tR = m["dsR"]
        # offset: las distancias del encoder son acumuladas; medimos relativo a aquí
        self._off = (motors["left"]["dist"], motors["right"]["dist"])
        self.start_t = now

    def step(self, motors, now):
        """Avanza el replay. Devuelve (done, u_l, u_r, reason)."""
        mL = motors["left"]["dist"] - self._off[0]
        mR = motors["right"]["dist"] - self._off[1]
        max_duty = min(config.MAX_DUTY, 1.0)
        u_l, u_r, done = replay_step(self.tL, self.tR, mL, mR, max_duty)
        if (now - self.start_t) > REPLAY_TIMEOUT_S:
            return True, 0.0, 0.0, "timeout maniobra"
        reason = "maniobra completa" if done else None
        return done, u_l, u_r, reason
