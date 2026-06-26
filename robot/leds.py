#!/usr/bin/env python3
"""
Driver de LEDs RGB del Duckiebot (HAT DTHUT v3.15).

Hardware confirmado: segundo PCA9685 en I2C-1 @ 0x40 (el de motores es 0x60).
Reutiliza la clase PCA9685 de drivers/duckie_motor.py: set_duty(canal, 0..1).

5 LEDs RGB = 15 canales (0..14). El mapeo canal->(LED, color) del HAT v3.15 se
VERIFICA con tools/test_leds.py --sweep (enciende canal por canal). El de abajo
es un punto de partida secuencial; ajústalo según lo que veas.

Polaridad: esta placa (DTHUT v3.15) tiene los LEDs de ÁNODO COMÚN -> encienden
con señal baja (duty 0 = encendido) y se apagan con señal alta. Por eso el
DEFAULT es invert=True: así un color pedido sale correcto y off() de verdad
apaga. Si tu placa fuera al revés, pasa invert=False.
"""
from smbus2 import SMBus

from drivers import duckie_motor as dm

LED_ADDR = 0x40

# Mapeo VERIFICADO en este robot con --sweep. LED -> (canal_R, canal_G, canal_B).
# Canales 3,4,5 = slot del LED central/top del HAT: NO conectado aquí (sweep sin
# color). Canal 15 = libre.
DEFAULT_CHANNEL_MAP = {
    "front_left":  (0, 1, 2),
    "front_right": (6, 7, 8),
    "rear_right":  (9, 10, 11),
    "rear_left":   (12, 13, 14),
}

# Colores nombrados (R, G, B) en 0..1.
COLORS = {
    "off":     (0.0, 0.0, 0.0),
    "red":     (1.0, 0.0, 0.0),
    "green":   (0.0, 1.0, 0.0),
    "blue":    (0.0, 0.0, 1.0),
    "white":   (1.0, 1.0, 1.0),
    "yellow":  (1.0, 0.8, 0.0),   # valor del LED_protocol.yaml original
    "cyan":    (0.0, 1.0, 1.0),
    "magenta": (1.0, 0.0, 1.0),
    "purple":  (1.0, 0.0, 1.0),
    "pink":    (1.0, 0.5, 0.5),   # del original
    "orange":  (1.0, 0.4, 0.0),
}


class RGBLEDs:
    def __init__(self, bus=None, addr=LED_ADDR, freq=60, invert=True,
                 brightness=1.0, channel_map=None):
        self._own_bus = bus is None
        self.bus = bus if bus is not None else SMBus(1)
        self.pca = dm.PCA9685(self.bus, addr)
        self.invert = invert
        self.brightness = max(0.0, min(1.0, brightness))
        self.channel_map = dict(channel_map) if channel_map else dict(DEFAULT_CHANNEL_MAP)
        self.pca.init(freq)    # init deja los canales en "motor-off" = LED encendido (ánodo común)
        self.off()             # baseline REAL apagado, respetando la polaridad

    # ---- canal crudo ----
    def raw_channel(self, ch, level):
        """level 0..1 (aplica brillo e inversión de polaridad)."""
        duty = max(0.0, min(1.0, level)) * self.brightness
        if self.invert:
            duty = 1.0 - duty
        self.pca.set_duty(ch, duty)

    # ---- por LED / por nombre ----
    def set_led(self, name, r, g, b):
        chR, chG, chB = self.channel_map[name]
        self.raw_channel(chR, r)
        self.raw_channel(chG, g)
        self.raw_channel(chB, b)

    def set_all(self, r, g, b):
        for name in self.channel_map:
            self.set_led(name, r, g, b)

    def color(self, name, color):
        self.set_led(name, *COLORS[color])

    def all_color(self, color):
        self.set_all(*COLORS[color])

    # ---- apagar / cerrar ----
    def off(self):
        for ch in range(16):
            self.raw_channel(ch, 0.0)

    def close(self):
        try:
            self.off()
        finally:
            if self._own_bus:
                try:
                    self.bus.close()
                except Exception:
                    pass
