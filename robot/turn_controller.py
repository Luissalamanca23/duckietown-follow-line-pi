#!/usr/bin/env python3
"""
Ejecución de un giro de intersección como ARCO CONTROLADO por TIEMPO.

A diferencia de la versión original (que terminaba el giro apenas re-aparecía la
línea amarilla, dando un giro brusco y perdiendo la pista), aquí el giro:

  1. ACELERA de forma controlada durante TURN_RAMP_S (rampa lineal de v y omega),
     evitando el tirón inicial al salir del rojo.
  2. Mantiene un (v, omega) fijo que describe un ARCO de ~90° girando la rueda
     EXTERIOR más rápido (lo hace la cinemática a partir de omega).
  3. Dura 'duration' segundos (right ~3 s; left más, por el arco mayor y el
     cambio de carril). SOLO puede terminar antes de tiempo si re-engancha el
     amarillo PASADA la fracción 'min_frac' del giro (cerca del final), para
     reanudar el seguimiento de forma suave, no abrupta.

El giro es time-based (con 'now' real), así que NO depende de los fps del lazo.
"""
from config import config


class TurnController:
    def __init__(self, table=None, completion_threshold=config.YELLOW_COMPLETION_THRESHOLD,
                 ramp_s=config.TURN_RAMP_S):
        self.table = table or config.TURN_TABLE
        self.completion_threshold = completion_threshold
        self.ramp_s = ramp_s
        self.action = "straight"
        self.start_t = 0.0
        self.elapsed = 0.0
        self.frame = 0          # solo para telemetría/overlay

    def valid(self, action):
        return action in self.table

    def start(self, action, now):
        self.action = action if action in self.table else "straight"
        self.start_t = now
        self.elapsed = 0.0
        self.frame = 0

    @property
    def params(self):
        return self.table[self.action]

    def step(self, yellow_px, now):
        """Avanza el giro. Devuelve (done, speed, omega, reason)."""
        p = self.params
        self.frame += 1
        self.elapsed = now - self.start_t
        duration = p["duration"]

        # Término por TIEMPO: arco de ~90° completado.
        if self.elapsed >= duration:
            return True, 0.0, 0.0, f"giro completo ({self.elapsed:.1f}s)"

        # Término anticipado SOLO cerca del final, al reenganchar la amarilla.
        if (self.elapsed >= duration * p.get("min_frac", 0.7)
                and yellow_px > self.completion_threshold):
            return True, 0.0, 0.0, \
                f"amarillo reenganchado ({yellow_px}px, {self.elapsed:.1f}s)"

        # Aceleración controlada: rampa lineal de v y omega (mismo factor ->
        # mismo radio de arco, solo acelera a lo largo de la curva).
        ramp = min(1.0, self.elapsed / self.ramp_s) if self.ramp_s > 0 else 1.0
        return False, p["v"] * ramp, p["omega"] * ramp, None
