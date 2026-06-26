#!/usr/bin/env python3
"""
Pantalla OLED 0.96" (SSD1306 128x64, I2C) en los 40 pines del HAT.

Driver mínimo sobre smbus2 (ya instalado; sin luma/adafruit) + render con PIL.
Un hilo propio lee un snapshot del ControlState y dibuja telemetría: IP, estado,
modo/armado, v, ω, fps, temp. Si la pantalla NO está conectada (no responde en
I2C), se desactiva sola y el resto del robot sigue igual — como led/qr en main.py.

Cableado: SDA=pin3 (GPIO2), SCL=pin5 (GPIO5)=bus 1, VCC=3V3 (pin1), GND.
Aparece en `i2cdetect -y 1` como 0x3C cuando está bien conectada.
"""
import time
import socket
import threading

from smbus2 import SMBus, i2c_msg
from PIL import Image, ImageDraw, ImageFont

from config import config


class SSD1306:
    """Lo justo del SSD1306 128x64: init + volcado de framebuffer por páginas."""
    def __init__(self, bus, addr=0x3C, width=128, height=64):
        self.bus, self.addr = bus, addr
        self.w, self.h = width, height
        self._pages = height // 8
        self._init_panel()

    def _cmd(self, *cmds):
        for c in cmds:
            self.bus.write_byte_data(self.addr, 0x00, c)   # 0x00 = control byte: comando

    def _init_panel(self):
        # Secuencia estándar de arranque (datasheet SSD1306, panel 128x64).
        self._cmd(0xAE, 0x20, 0x00, 0xB0, 0xC8, 0x00, 0x10, 0x40,
                  0x81, 0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3, 0x00,
                  0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB, 0x40,
                  0x8D, 0x14, 0xAF)

    def show(self, img):
        """img: PIL '1' (1-bit) de 128x64 -> framebuffer SSD1306 (paginado vertical)."""
        px = img.load()
        buf = bytearray(self.w * self._pages)
        for page in range(self._pages):
            base = page * self.w
            for x in range(self.w):
                bits = 0
                for bit in range(8):
                    if px[x, page * 8 + bit]:
                        bits |= (1 << bit)
                buf[base + x] = bits
        self._cmd(0x21, 0, self.w - 1, 0x22, 0, self._pages - 1)  # rango col/página completo
        # datos en bloques (control byte 0x40); i2c_msg evita el límite de 32 B de smbus
        for i in range(0, len(buf), 1024):
            chunk = bytes([0x40]) + bytes(buf[i:i + 1024])
            self.bus.i2c_rdwr(i2c_msg.write(self.addr, chunk))


def _ip():
    """IP local (sin tráfico real: solo elige la interfaz de salida)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except OSError:
        return "sin red"
    finally:
        s.close()


def _temp_c():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read().strip()) / 1000.0
    except OSError:
        return None


class OledDisplay:
    """Hilo que refresca la OLED con la telemetría del snapshot (get_state())."""
    def __init__(self, get_state, bus_num=config.OLED_BUS, addr=config.OLED_ADDR,
                 hz=config.OLED_HZ):
        self.get_state = get_state
        self._bus = SMBus(bus_num)
        self._panel = SSD1306(self._bus, addr=addr)     # lanza si no responde -> main lo captura
        px = config.OLED_FONT_PX
        try:    # mono = columnas alineadas para telemetría; cae a la bitmap si falta
            self._font = ImageFont.truetype(
                "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", px)
        except OSError:
            self._font = ImageFont.load_default()
        self._lh = px + 1                               # alto de línea -> 6 líneas en 64 px
        self._period = 1.0 / max(0.5, hz)
        self._ip = _ip()
        self._ip_t = 0.0
        self._stop = threading.Event()
        self._thr = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thr.start()
        return self

    def _run(self):
        while not self._stop.is_set():
            try:
                self._draw(self.get_state() or {})
            except Exception:
                pass            # un glitch I2C no debe matar el hilo
            self._stop.wait(self._period)

    _ACT = {"left": "IZQ", "right": "DER", "straight": "RECTO"}

    def _draw(self, s):
        now = time.time()
        if now - self._ip_t > 10.0:         # la IP cambia raro: refresca cada 10 s
            self._ip = _ip(); self._ip_t = now
        img = Image.new("1", (self._panel.w, self._panel.h), 0)
        d = ImageDraw.Draw(img)

        st = s.get("state", "-")
        found = s.get("found", False)
        rf = (s.get("red_frac") or 0.0) * 100.0
        armed, estop = s.get("armed"), s.get("estop")
        t = _temp_c()
        err = s.get("i2c_err") or 0

        # L1 — barra de estado: modo, armado/paro, fps, temp (o glitches I2C)
        mode = (s.get("mode") or "sim").upper()
        arm = "PARO" if estop else ("ARM" if armed else "off")
        tail = f"e{err}" if err else (f"{t:.0f}C" if t is not None else "")
        l1 = f"{mode:<4} {arm:<4}{s.get('fps',0):>2}f {tail}"

        # L2 — titular contextual: lo que el robot está haciendo AHORA
        if st == "FOLLOW_LINE":
            l2 = "SIGUE LINEA" if found else "! SIN LINEA"
        elif st in ("STOP_AT_RED", "ALIGN_RED"):
            l2 = f"PARA rojo {rf:.0f}%"
        elif st == "TURNING":
            l2 = f"GIRO {self._ACT.get(s.get('action'), s.get('action') or '')}"
        elif st == "QR_ACTION":
            q = s.get("qr") or {}
            l2 = f"QR {q.get('id','?')} {q.get('accion','')}"
        elif st == "AT_BASE":
            l2 = "BASE 'I'"
        else:
            l2 = st

        # L3/L4 — control y duty por rueda
        l3 = f"v{s.get('v',0.0):+.2f}  w{s.get('omega',0.0):+.2f}"
        l4 = f"L{s.get('u_l',0.0):+.2f}  R{s.get('u_r',0.0):+.2f}"

        # L5 — percepción: cuánto amarillo ve + cuánto rojo (acercándose a cruce)
        l5 = f"amar{s.get('yellow_px',0):>5} roj{rf:>2.0f}%"

        # L6 — misión/salud: IP en setup (desarmado); ruta u odometría en marcha
        rt = s.get("route")
        if not armed:
            l6 = self._ip                   # para conectarse a la web
        elif rt:
            seq = "".join(c[:1].upper() for c in (rt.get("commands") or []))[:6]
            l6 = f"ruta {rt.get('completed',0)}/{rt.get('total',0)} {seq}"
        elif s.get("rpm"):
            rl, rr = s["rpm"]
            l6 = f"rpm{rl:>4.0f}/{rr:<4.0f}{s.get('theta',0.0):>3.0f}o"
        else:
            l6 = self._ip

        for i, ln in enumerate((l1, l2, l3, l4, l5, l6)):
            d.text((0, i * self._lh), str(ln)[:21], font=self._font, fill=1)
        self._panel.show(img)

    def close(self):
        self._stop.set()
        try:
            self._panel._cmd(0xAE)          # display OFF
            self._bus.close()
        except Exception:
            pass


def _demo():
    """Prueba directa contra la OLED real. Correr: python3 -m robot.oled"""
    d = OledDisplay(lambda: {"state": "FOLLOW_LINE", "mode": "real", "armed": True,
                             "v": 0.2, "omega": -0.3, "fps": 30}).start()
    print("Dibujando en la OLED 5 s (Ctrl-C para cortar)...")
    try:
        time.sleep(5)
    finally:
        d.close()
        print("OK")


if __name__ == "__main__":
    _demo()
