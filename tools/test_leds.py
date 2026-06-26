#!/usr/bin/env python3
"""
Prueba/control de los LEDs RGB (PCA9685 @ 0x40). Sirve para VERIFICAR el mapeo
canal->(LED,color) del HAT y para cambiar colores a mano.

USO (desde la carpeta del proyecto):
    python3 -m tools.test_leds --sweep              # enciende canal 0..15 uno a uno
    python3 -m tools.test_leds --all red            # todos los LEDs en rojo
    python3 -m tools.test_leds --led front_left --color blue
    python3 -m tools.test_leds --chan 6 --level 1.0 # fija un canal crudo y espera
    python3 -m tools.test_leds --cycle              # cicla colores en todos
    python3 -m tools.test_leds --off
Opciones globales: --no-invert  --freq 60  --bright 1.0  --addr 0x40  --dur 1.2
(Esta placa es ánodo común: por defecto se invierte la polaridad.)
Colores: red green blue white yellow cyan magenta orange purple off
"""
import sys
import time
import argparse

from robot.leds import RGBLEDs, COLORS, DEFAULT_CHANNEL_MAP


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweep", action="store_true",
                    help="enciende cada canal 0..15 uno a la vez (mapea LED/color)")
    ap.add_argument("--all", metavar="COLOR", help="pone todos los LEDs en COLOR")
    ap.add_argument("--led", help="nombre de LED del mapa (front_left, ...)")
    ap.add_argument("--color", help="color para --led")
    ap.add_argument("--chan", type=int, help="canal crudo 0..15")
    ap.add_argument("--level", type=float, default=1.0, help="nivel 0..1 para --chan")
    ap.add_argument("--cycle", action="store_true", help="cicla colores en todos")
    ap.add_argument("--off", action="store_true", help="apaga todo y sale")
    ap.add_argument("--list", action="store_true", help="muestra mapa y colores")
    ap.add_argument("--no-invert", dest="invert", action="store_false", default=True,
                    help="desactiva la inversión (esta placa es ánodo común; por defecto SÍ invierte)")
    ap.add_argument("--freq", type=float, default=60.0)
    ap.add_argument("--bright", type=float, default=1.0)
    ap.add_argument("--addr", type=lambda x: int(x, 0), default=0x40)
    ap.add_argument("--dur", type=float, default=1.2, help="segundos por paso")
    a = ap.parse_args()

    if a.list:
        print("Mapa por defecto LED -> (R,G,B canales):")
        for n, ch in DEFAULT_CHANNEL_MAP.items():
            print(f"  {n:12s} {ch}")
        print("Colores:", ", ".join(COLORS))
        return 0

    leds = RGBLEDs(addr=a.addr, freq=a.freq, invert=a.invert, brightness=a.bright)
    try:
        if a.off:
            leds.off(); print("LEDs apagados."); return 0

        if a.sweep:
            print("SWEEP: enciendo cada canal a tope, 1 a la vez. "
                  "Anota qué LED y color enciende cada canal. Ctrl-C para cortar.")
            for ch in range(16):
                leds.off()
                leds.raw_channel(ch, 1.0)
                print(f"  canal {ch:2d} -> ON")
                time.sleep(a.dur)
            leds.off()
            print("Fin del sweep.")
            return 0

        if a.chan is not None:
            leds.off()
            leds.raw_channel(a.chan, a.level)
            print(f"canal {a.chan} = {a.level}. Ctrl-C para apagar.")
            _wait()
            return 0

        if a.all:
            leds.all_color(a.all)
            print(f"todos -> {a.all}. Ctrl-C para apagar.")
            _wait()
            return 0

        if a.led and a.color:
            leds.color(a.led, a.color)
            print(f"{a.led} -> {a.color}. Ctrl-C para apagar.")
            _wait()
            return 0

        if a.cycle:
            seq = ["red", "green", "blue", "yellow", "cyan", "magenta", "white"]
            print("Ciclando colores en todos los LEDs. Ctrl-C para apagar.")
            i = 0
            while True:
                leds.all_color(seq[i % len(seq)])
                print("  ->", seq[i % len(seq)])
                i += 1
                time.sleep(a.dur)

        ap.print_help()
        return 0
    except KeyboardInterrupt:
        pass
    finally:
        leds.close()
    return 0


def _wait():
    while True:
        time.sleep(0.5)


if __name__ == "__main__":
    sys.exit(main())
