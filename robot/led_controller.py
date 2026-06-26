#!/usr/bin/env python3
"""
Luces del seguidor por estado de la máquina (Phase 4).

Mapea el estado del LineFollowerSM a un patrón de los 4 LEDs RGB y lo aplica.
Look tipo auto + señales de Duckietown:
  - FOLLOW_LINE      -> faros: delanteras BLANCAS, traseras ROJAS.
  - STOP_AT_RED      -> las 4 en ROJO (frenando en intersección).
  - TURNING left/right -> intermitente ÁMBAR del lado del giro; el resto, faros.
  - TURNING straight -> faros normales.

Solo escribe en el bus I2C cuando el patrón cambia (incluye los flancos del
parpadeo), así no satura el bus compartido con los motores. Cada escritura de
canal es una transacción I2C atómica (el kernel serializa el adaptador), por lo
que un SMBus propio para los LEDs (0x40) convive sin choques con los motores (0x60).
"""
from config import config
from robot.leds import RGBLEDs

WHITE = (1.0, 1.0, 1.0)
RED   = (1.0, 0.0, 0.0)
AMBER = (1.0, 0.4, 0.0)
OFF   = (0.0, 0.0, 0.0)

_ALL = ("front_left", "front_right", "rear_left", "rear_right")


class LedController:
    def __init__(self, leds=None, blink_hz=2.5, qr_blink_period=config.QR_BLINK_PERIOD):
        self.leds = leds if leds is not None else RGBLEDs()
        self.blink_hz = blink_hz
        self.qr_blink_period = qr_blink_period
        self._applied = {}     # último (r,g,b) escrito por LED -> escribe solo diffs

    def base(self):
        return {"front_left": WHITE, "front_right": WHITE,
                "rear_left": RED, "rear_right": RED}

    def update(self, state, action, now, info=None):
        if state == "QR_ACTION":
            pattern = self._qr_pattern(info, now)
        elif state in ("STOP_AT_RED", "AT_BASE"):
            pattern = {name: RED for name in _ALL}
        elif state == "TURNING":
            pattern = self.base()
            on = int(now * self.blink_hz * 2) % 2 == 0   # toggle a blink_hz
            blink = AMBER if on else OFF
            if action == "left":
                pattern["front_left"] = blink
                pattern["rear_left"] = blink
            elif action == "right":
                pattern["front_right"] = blink
                pattern["rear_right"] = blink
        else:   # FOLLOW_LINE (u otros): faros normales
            pattern = self.base()
        self._apply(pattern)

    def _qr_pattern(self, info, now):
        """Patrón de luces de una acción QR: enciende el grupo indicado por tipo_luz
        EXACTAMENTE 'repeticiones' veces (parpadeo), luego se apaga el resto de la
        espera. delantera->blanco, trasera->rojo, todas->blanco."""
        qr = (info or {}).get("qr") or {}
        tipo = qr.get("tipo_luz", "todas")
        if tipo == "delantera":
            targets = {"front_left": WHITE, "front_right": WHITE}
        elif tipo == "trasera":
            targets = {"rear_left": RED, "rear_right": RED}
        else:
            targets = {n: WHITE for n in _ALL}
        reps = int(qr.get("repeticiones", 1) or 1)
        period = self.qr_blink_period
        start = (info or {}).get("qr_start")
        elapsed = (now - start) if start is not None else 0.0
        if elapsed < reps * period:
            on = (elapsed % period) < (period * 0.5)   # mitad encendido / mitad apagado = 1 parpadeo
        else:
            on = False                                  # N parpadeos hechos -> apagado el resto
        pattern = {n: OFF for n in _ALL}
        if on:
            pattern.update(targets)
        return pattern

    def _apply(self, pattern):
        for name, rgb in pattern.items():
            if self._applied.get(name) != rgb:
                try:
                    self.leds.set_led(name, *rgb)
                    self._applied[name] = rgb   # marca SOLO si la escritura I2C tuvo éxito
                except Exception:
                    pass                        # glitch I2C: reintenta el próximo frame

    def off(self):
        try:
            self.leds.off()
        except Exception:
            pass
        self._applied = {}

    def close(self):
        try:
            self.leds.close()
        except Exception:
            pass
