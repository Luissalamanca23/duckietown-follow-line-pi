#!/usr/bin/env python3
"""
Web final del seguidor (puerto 8082). Todo en una página:
  - vista de la MÁSCARA amarilla con overlay (recuadro/centro/objetivo), no la cámara cruda
  - Iniciar / Detener (arma/desarma motores) + toggle SIM/REAL + PARO de emergencia
  - parámetros/telemetría (estado, v, ω, duty, fps, px, RPM, odometría, ruta)
  - indicador de movimiento: volante (ω) + barras de rueda (u_l/u_r) + velocidad
  - controles: slider de velocidad, editor de ruta, sliders HSV en vivo, reset

La web solo deja "intenciones" en ControlState; el lazo (main.py) las aplica.
"""
import os
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from config import config

PORT = 8082
TRACK_IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "image.png")


def render_mask(frame, det, vision):
    """Máscara amarilla (línea resaltada sobre negro) + overlay de detección."""
    mask, crop_top, _ = vision.yellow_mask(frame)
    h, w = frame.shape[0], frame.shape[1]
    canvas = np.zeros((h, w, 3), np.uint8)
    region = canvas[crop_top:, :]
    region[mask > 0] = (0, 255, 255)              # amarillo (BGR) donde detecta
    # máscara de ROJO (intersecciones) en su banda inferior
    rmask, ry0 = vision.red_mask(frame)
    rh = rmask.shape[0]
    canvas[ry0:ry0 + rh, :][rmask > 0] = (0, 0, 255)                  # rojo (BGR)
    cv2.rectangle(canvas, (0, ry0), (w - 1, ry0 + rh - 1), (0, 0, 170), 1)  # banda RED_ROI
    cv2.line(canvas, (0, crop_top), (w, crop_top), (90, 90, 90), 1)   # línea de recorte
    if det is not None:
        cx = det.frame_w // 2
        cv2.line(canvas, (cx, crop_top), (cx, h), (120, 60, 0), 1)    # centro
        if det.found:
            if det.chosen is not None:
                cv2.drawContours(canvas, [det.chosen + (0, crop_top)], -1, (0, 200, 0), 1)
            x, y, bw, bh = det.x, det.y + crop_top, det.w, det.h
            cv2.rectangle(canvas, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
            tx = int(det.x + config.SIZE_RATIO * (det.y + det.h / 2.0))
            cv2.circle(canvas, (tx, y + bh), 6, (0, 0, 255), -1)
    ok, buf = cv2.imencode(".jpg", canvas)
    return buf.tobytes() if ok else None


# --------- salud del sistema (Raspberry Pi): solo lectura de /proc y vcgencmd ---------
_cpu_prev = {"idle": 0.0, "total": 0.0}   # ponytail: global compartido; el % es del intervalo entre polls (1 cliente)


def _read_cpu_pct():
    try:
        with open("/proc/stat") as f:
            v = [float(x) for x in f.readline().split()[1:]]
        idle = v[3] + (v[4] if len(v) > 4 else 0.0)   # idle + iowait
        total = sum(v)
        di, dt = idle - _cpu_prev["idle"], total - _cpu_prev["total"]
        _cpu_prev["idle"], _cpu_prev["total"] = idle, total
        return round(100.0 * (1.0 - di / dt), 1) if dt > 0 else None
    except Exception:
        return None


def _read_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except Exception:
        return None


def _read_freq():
    try:
        with open("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq") as f:
            return round(int(f.read().strip()) / 1000)   # MHz
    except Exception:
        return None


def _read_mem():
    try:
        d = {}
        with open("/proc/meminfo") as f:
            for line in f:
                k, _, rest = line.partition(":")
                d[k] = int(rest.split()[0])              # kB
        tot, avail = d.get("MemTotal", 0), d.get("MemAvailable", 0)
        return {"total_mb": round(tot / 1024), "used_mb": round((tot - avail) / 1024),
                "used_pct": round(100.0 * (tot - avail) / tot, 1) if tot else None}
    except Exception:
        return {}


def _read_throttled():
    try:
        import subprocess
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                             text=True, timeout=1).stdout
        val = int(out.strip().split("=")[1], 16)
        return {"undervolt_now": bool(val & 0x1), "throttled_now": bool(val & 0x4),
                "undervolt_ever": bool(val & 0x10000), "throttled_ever": bool(val & 0x40000)}
    except Exception:
        return {}


def _health_json():
    up = None
    try:
        with open("/proc/uptime") as f:
            up = int(float(f.read().split()[0]))
    except Exception:
        pass
    try:
        load1 = round(os.getloadavg()[0], 2)
    except Exception:
        load1 = None
    return {"cpu_pct": _read_cpu_pct(), "temp_c": _read_temp(), "freq_mhz": _read_freq(),
            "load1": load1, "mem": _read_mem(), "throttle": _read_throttled(), "uptime_s": up}


class WebApp:
    def __init__(self, control_state, vision, port=PORT):
        self.cs = control_state
        self.vision = vision
        self.port = port
        self._srv = None

    def start(self):
        cs, vision = self.cs, self.vision

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype="application/json"):
                b = body.encode() if isinstance(body, str) else body
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(b)))
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                try:
                    self.wfile.write(b)
                except Exception:
                    pass

            def _body(self):
                try:
                    n = int(self.headers.get("Content-Length", 0) or 0)
                except ValueError:
                    n = 0
                n = max(0, min(65536, n))
                raw = self.rfile.read(n) if n else b""
                try:
                    return json.loads(raw or b"{}")
                except Exception:
                    return {}

            def do_GET(self):
                if self.path == "/" or self.path.startswith("/index"):
                    self._send(200, PAGE, "text/html; charset=utf-8")
                elif self.path.startswith("/mask.jpg"):
                    snap = cs.snapshot()
                    if snap["frame"] is None:
                        self._send(503, "{}"); return
                    jpg = render_mask(snap["frame"], snap["det"], vision)
                    if jpg is None:
                        self._send(500, "{}"); return
                    self._send(200, jpg, "image/jpeg")
                elif self.path.startswith("/raw.jpg"):
                    snap = cs.snapshot()
                    if snap["frame"] is None:
                        self._send(503, "{}"); return
                    ok, buf = cv2.imencode(".jpg", snap["frame"])
                    if not ok:
                        self._send(500, "{}"); return
                    self._send(200, buf.tobytes(), "image/jpeg")
                elif self.path.startswith("/track.png"):
                    try:                                  # imagen cenital de la pista para el mapa
                        with open(TRACK_IMG, "rb") as f:
                            self._send(200, f.read(), "image/png")
                    except OSError:
                        self._send(404, "{}")             # sin imagen -> el mapa usa la grilla
                elif self.path == "/state":
                    self._send(200, json.dumps(_state_json(cs.snapshot())))
                elif self.path == "/health":
                    self._send(200, json.dumps(_health_json()))
                else:
                    self._send(404, "{}")

            def do_POST(self):
                p, d = self.path, self._body()
                if p == "/start":
                    cs.start()
                elif p == "/stop":
                    cs.stop()
                elif p == "/estop":
                    cs.set_estop()
                elif p == "/clear_estop":
                    cs.clear_estop()
                elif p == "/mode":
                    cs.set_mode(d.get("mode"))
                elif p == "/speed":
                    cs.set_speed(d.get("v"))
                elif p == "/route":
                    cs.request_route(d.get("commands", []))
                elif p == "/reset":
                    cs.request_reset()
                elif p == "/manual_mode":
                    cs.set_manual(d.get("on"))
                elif p == "/manual":
                    cs.set_manual_cmd(d.get("left", 0), d.get("right", 0))
                elif p == "/hsv":
                    lo, hi = d.get("lower"), d.get("upper")
                    if lo and hi and len(lo) == 3 and len(hi) == 3:
                        cs.request_hsv(lo, hi)
                elif p == "/hsv_red":               # rojo de intersección (2 rangos), NO el amarillo
                    r = d.get("ranges")
                    if (isinstance(r, list) and len(r) == 4
                            and all(isinstance(x, list) and len(x) == 3 for x in r)):
                        cs.request_hsv_red(*r)
                else:
                    self._send(404, "{}"); return
                self._send(200, json.dumps({"ok": True}))

        self._srv = ThreadingHTTPServer(("0.0.0.0", self.port), H)
        threading.Thread(target=self._srv.serve_forever, daemon=True).start()
        return self


def _state_json(s):
    det = s["det"]
    dt = s["dt"]
    out = {
        "state": s["info"].get("state", "FOLLOW_LINE"),
        "action": s["info"].get("action"),
        "v": round(s["v"], 3), "omega": round(s["omega"], 3),
        "u_l": round(s["u_l"], 3), "u_r": round(s["u_r"], 3),
        "fps": round(1.0 / dt, 1) if dt > 0 else 0,
        "armed": s["armed"], "mode": s["mode"], "estop": s["estop"],
        "manual": s["manual"],
        "speed": round(s["speed"], 3),
        "red_px": s["info"].get("red_px", 0),
        "red_frac": s["info"].get("red_frac", 0),
        "curviness": s["info"].get("curviness", 0),
        "route": s["info"].get("route"),
        "qr": s["info"].get("qr"),
        "qr_last": s["info"].get("qr_last"),
        "qr_elapsed": s["info"].get("qr_elapsed"),
    }
    if det is not None:
        out["vision"] = {"found": det.found, "x": det.x, "y": det.y,
                         "w": det.w, "h": det.h, "yellow_px": det.yellow_px,
                         "frame_w": det.frame_w}
    if s["motors"] is not None:
        out["motors"] = s["motors"]
    if s["hsv"] is not None:
        out["hsv"] = {"lower": list(s["hsv"][0]), "upper": list(s["hsv"][1])}
    return out


PAGE = r"""<!DOCTYPE html><html lang=es><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1,maximum-scale=1">
<title>Duckiebot — Seguidor</title>
<style>
/* Réplica del tema "modern" de Compose (Bootstrap 3): topbar azul + sidebar (amarillo->ROJO Raspberry Pi),
   panels blancos sobre #F7F7F6, Helvetica Neue 14px + monospace en el menú. */
:root{--bg:#F7F7F6;--card:#fff;--mut:#757575;--tx:#333;--ok:#5cb85c;--bad:#d9534f;--ac:#C51A4A;--blue:#2c5686;--bd:#ddd}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--tx);font-family:"Helvetica Neue",Helvetica,Arial,sans-serif;font-size:14px;line-height:1.43}
#app{display:flex;min-height:100vh;background:#fff;border:1px solid #000;overflow:hidden}
#sidebar{width:280px;flex:none;color:#fff;display:flex;flex-direction:column;padding:0 10px;background:linear-gradient(143deg,#b11743 0%,#C51A4A 100%);box-shadow:inset 20px 20px 20px 0 #C51A4A,1px 1px 20px 0 #989898}
#brand{display:flex;align-items:center;gap:10px;padding:14px 5px 8px;font-size:20px;font-weight:700}
#brand .berry{width:22px;height:22px;border-radius:50%;background:#fff;flex:none;box-shadow:0 0 0 3px rgba(255,255,255,.22)}
#brand small{display:block;font-size:11px;font-weight:400;opacity:.85}
#sidebar hr{border:none;border-top:1px solid rgba(255,255,255,.3);margin:4px 0 10px;width:100%}
.navbtn{display:block;width:100%;text-align:left;background:transparent;color:#fff;border:none;border-radius:10px;height:42px;padding:10px 12px;margin:4px 0;font-family:monospace;font-size:11pt;text-transform:uppercase;letter-spacing:.5px;cursor:pointer;transition:.12s}
.navbtn:hover{background:#9e153b}
.navbtn.active{background:#fff3ec;color:#030303;font-weight:700}
#sidefoot{margin-top:auto;font-size:8pt;opacity:.85;display:flex;flex-direction:column;gap:6px;padding:10px 6px}
#mainwrap{flex:1;display:flex;flex-direction:column;min-width:0;border-left:1px solid lightgrey}
#topbar{position:relative;height:80px;flex:none;color:#1e1e1e;display:flex;align-items:center;gap:14px;padding:10px 10px 10px 30px;background:linear-gradient(22deg,#1f3c5e 0%,#2c5686 100%);box-shadow:inset -20px 20px 20px 0 #2c5686,20px 3px 20px 0 #989898;z-index:2}
#topbar::after{content:"";position:absolute;left:0;right:0;bottom:0;height:5px;background:#C51A4A}
#topbar .badge,#topbar button{font-size:14px}
#ptitle{font-size:x-large;font-weight:600;margin-right:auto;color:#1e1e1e}
#content{flex:1;overflow:auto;padding:18px 24px}
#dot{width:11px;height:11px;border-radius:50%;background:var(--bad);transition:.2s;flex:none}
.badge{font-size:12px;padding:3px 10px;border-radius:4px;background:rgba(255,255,255,.18);color:#fff}
.badge.on{background:var(--ok);color:#fff}.badge.warn{background:#f0ad4e;color:#3a2e00}.badge.bad{background:var(--bad);color:#fff}
.grid{display:grid;grid-template-columns:1.1fr .9fr;gap:16px}@media(max-width:820px){.grid{grid-template-columns:1fr}}
.card{background:#fff;border:1px solid #ddd;border-radius:4px;box-shadow:0 1px 1px rgba(0,0,0,.05);margin-bottom:20px;padding:0 15px 15px}
.card h2{margin:0 -15px 15px;padding:10px 15px;font-size:14px;font-weight:600;color:#333;background:#f5f5f5;border-bottom:1px solid #ddd;border-radius:4px 4px 0 0}
img#mask,img#mask2{width:100%;border-radius:4px;background:#000;display:block}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
button{border:1px solid transparent;border-radius:4px;padding:7px 14px;font-weight:400;font-size:14px;color:#fff;cursor:pointer}
.go{background:#5cb85c;border-color:#4cae4c}.go.on{background:#449d44}.halt{background:#6c757d;border-color:#5a6268}
.estop{background:var(--bad);border-color:#b92c28;flex:1;font-size:16px;padding:12px;font-weight:700}
.tg{background:#fff;color:#333;border-color:#ccc}.tg.real{background:var(--blue);color:#fff;border-color:#26517d}
.tele{display:grid;grid-template-columns:1fr 1fr;gap:8px 6px;font-size:13px}
.tele div b{color:#111}.tele .k{color:var(--mut)}
canvas{background:#fff;border:1px solid var(--bd);border-radius:4px;display:block;width:100%;max-width:360px;margin:0 auto}
input[type=range]{width:100%;accent-color:var(--ac)}
.hsv label{font-size:12px;color:var(--mut);display:flex;justify-content:space-between}
input#route,input[type=number]{padding:7px;border-radius:4px;border:1px solid #ccc;background:#fff;color:#333}
input#route{width:100%}
small{color:var(--mut)}.mono{font-family:monospace}
.gauge{margin:12px 0}
.gauge .lab{display:flex;justify-content:space-between;font-size:12px;margin-bottom:4px;color:#555}
.gauge .bar{height:16px;background:#eee;border:1px solid #e0e0e0;border-radius:3px;overflow:hidden}
.gauge .fill{height:100%;background:var(--ac);width:0;transition:width .3s}
@media(max-width:760px){#app{flex-direction:column}#sidebar{width:100%;flex-direction:row;flex-wrap:wrap;align-items:center;padding:10px}#brand{margin-right:auto}#sidebar hr{display:none}.navbtn{width:auto;height:36px;margin:2px}#sidefoot{display:none}#content{padding:12px}}
</style></head><body>
<div id=app>
<aside id=sidebar>
  <div id=brand><span class=berry></span><span>Raspberry Pi<small>Duckiebot · Seguidor</small></span></div>
  <hr>
  <button id=tbAuto class="navbtn active">Autónomo</button>
  <button id=tbMan class=navbtn>Mission Control</button>
  <button id=tbHealth class=navbtn>Salud</button>
  <button id=tbHsv class=navbtn>HSV</button>
  <button id=tbMap class=navbtn>Mapa</button>
  <button id=tbQr class=navbtn>QR</button>
  <div id=sidefoot>
    <span><b id=armb class=badge>DESARMADO</b> <b id=modeb class=badge>SIM</b></span>
    <span>powered by Raspberry Pi 5</span>
  </div>
</aside>
<div id=mainwrap>
<header id=topbar>
  <span id=dot></span><span id=ptitle>Autónomo</span>
  <span id=stb class=badge>—</span>
  <button id=bMode class=tg>Modo: SIM</button>
  <button id=bEstop class=estop style="flex:none;max-width:150px">PARO</button>
</header>
<main id=content>

<div id=tab-auto>
<div class=row style="margin-bottom:16px">
  <button id=bGo class=go>Iniciar</button>
  <button id=bStop class=halt>Detener</button>
</div>

<div class=grid>
  <div>
    <div class=card><h2>Máscara + seguimiento</h2><img id=mask alt="máscara"></div>
  </div>
  <div>
    <div class=card><h2>Movimiento</h2><canvas id=viz width=360 height=180></canvas></div>
    <div class=card><h2>Parámetros</h2>
      <div class=tele>
        <div><span class=k>Estado</span> <b id=t_state>—</b></div>
        <div><span class=k>FPS</span> <b id=t_fps>0</b></div>
        <div><span class=k>v</span> <b id=t_v>0</b> m/s</div>
        <div><span class=k>ω</span> <b id=t_w>0</b> rad/s</div>
        <div><span class=k>duty L</span> <b id=t_ul>0</b></div>
        <div><span class=k>duty R</span> <b id=t_ur>0</b></div>
        <div><span class=k>amarillo px</span> <b id=t_yp>0</b></div>
        <div><span class=k>rojo px</span> <b id=t_rp>0</b></div>
        <div><span class=k>RPM L/R</span> <b id=t_rpm>—</b></div>
        <div><span class=k>odom θ</span> <b id=t_th>—</b></div>
        <div style="grid-column:1/3"><span class=k>ruta</span> <b id=t_route>—</b></div>
        <div style="grid-column:1/3"><span class=k>QR</span> <b id=t_qr>—</b></div>
        <div><span class=k>glitch I2C</span> <b id=t_i2c>0</b></div>
      </div>
    </div>
  </div>
</div>

<div class=grid>
  <div class=card><h2>Velocidad</h2>
    <div class=row><input type=range id=sp min=0 max=40 value=20><b id=spv>0.20</b> m/s</div>
  </div>
  <div class=card><h2>Ruta (intersecciones)</h2>
    <input id=route placeholder="straight, right, right, straight">
    <div class=row style="margin-top:8px"><button class=tg id=bRoute>Aplicar ruta</button>
      <button class=tg id=bReset>Reset odom</button></div>
  </div>
</div>

<div class=card><h2>Afinar HSV (línea amarilla)</h2>
  <div class=hsv id=hsvbox></div>
  <small>Mueve los sliders y observa la máscara. Se aplica en vivo.</small>
</div>
</div><!-- /tab-auto -->

<div id=tab-manual style="display:none">
  <div class=card><h2>Mission Control — joystick</h2>
    <small>Modo <b>REAL</b>. Arrastra el joystick (o usa el pad / <b>WASD</b> abajo). Soltar = freno.</small>
    <canvas id=jstick width=300 height=300 style="max-width:300px;touch-action:none;margin:12px auto 0"></canvas>
  </div>
  <div class=card><h2>Pad direccional — acomodar el robot</h2>
    <small>Requiere modo <b>REAL</b>. Mantén presionado; suelta para frenar.
    Teclado: <b>W A S D</b> o flechas, barra espaciadora = freno.</small>
    <div class=row style="margin-top:10px"><label>Velocidad manual <b id=mspv>0.30</b></label>
      <input type=range id=msp min=10 max=80 value=30 style="flex:1"></div>
    <div style="display:grid;grid-template-columns:repeat(3,76px);gap:8px;justify-content:center;margin-top:12px">
      <span></span><button class=pad data-dir=F style="background:#2a2f3a;font-size:26px;padding:18px 0">▲</button><span></span>
      <button class=pad data-dir=L style="background:#2a2f3a;font-size:26px;padding:18px 0">◄</button>
      <button class=pad data-dir=S style="background:#7a2230;font-size:26px;padding:18px 0">■</button>
      <button class=pad data-dir=R style="background:#2a2f3a;font-size:26px;padding:18px 0">►</button>
      <span></span><button class=pad data-dir=B style="background:#2a2f3a;font-size:26px;padding:18px 0">▼</button><span></span>
    </div>
  </div>
  <div class=card><h2>Cámara (máscara)</h2>
    <img id=mask2 style="width:100%;border-radius:10px;background:#000" alt="máscara"></div>
</div><!-- /tab-manual -->

<div id=tab-hsv style="display:none">
  <div class=card><h2>Calibrador HSV — muestrea la pista</h2>
    <small>1) <b>Capturar</b> · 2) clic sobre la línea <b>amarilla</b> en varios puntos/distancias ·
    3) <b>Calcular</b> · 4) <b>Aplicar</b>. Muestrea con sombra y con luz para un rango robusto.</small>
    <div class=row style="margin-top:8px">
      <button class=tg id=hCap>Capturar</button>
      <button class=tg id=hClear>Limpiar puntos</button>
      <b id=hCount class=k>0 px</b>
    </div>
    <canvas id=hView style="width:100%;border-radius:10px;background:#000;display:block;touch-action:none;margin-top:8px"></canvas>
    <div class=row style="margin-top:8px">
      <button class=tg id=hPreYel style="background:#7a6a1f">Amarillo</button>
      <button class=tg id=hPreRed style="background:#7a2230">Rojo</button>
      <label class=k style="flex:1">cobertura <b id=hCovV>95</b>% <input type=range id=hCov min=70 max=100 value=95 style="width:100%"></label>
    </div>
    <div class=row>
      <label class=k>margen H <input type=number id=hPadH value=5 min=0 max=90 style="width:48px"></label>
      <label class=k>S <input type=number id=hPadS value=20 min=0 max=255 style="width:54px"></label>
      <label class=k>V <input type=number id=hPadV value=30 min=0 max=255 style="width:54px"></label>
    </div>
    <div class=row>
      <button class=go id=hCalc>Calcular HSV</button>
      <button class=go id=hApply style="background:#1f7a44">Aplicar al seguidor</button>
    </div>
    <pre id=hOut style="background:#11151c;padding:10px;border-radius:8px;white-space:pre-wrap;font-size:12px">Captura y muestrea la línea amarilla…</pre>
  </div>
</div><!-- /tab-hsv -->

<div id=tab-map style="display:none">
  <div class=card><h2>Mapa (odometría = GPS · trazo virtual)</h2>
    <canvas id=map width=600 height=420 style="width:100%;max-width:600px;background:#0b0e13;border-radius:10px;display:block;margin:0 auto;touch-action:none"></canvas>
    <div class=row style="margin-top:8px"><button class=tg id=bMapClr>Limpiar mapa</button>
      <button class=tg id=bMapCal>Calibrar (2 puntos)</button>
      <button class=tg id=bMapCalClr>Borrar calibración</button>
      <label class=k style="flex:1">fondo <input type=range id=mapOp min=0 max=100 value=70 style="width:90px"></label></div>
    <small id=mapMsg style="display:block;margin-top:6px">Sin calibrar: vista auto-encuadre sobre grilla. Calibra para superponer la pista real.</small>
    <small style="display:block;margin-top:4px;color:#566">Solo lectura. No afecta el seguimiento ni las intersecciones.</small>
  </div>
  <div class=card><h2>Objetivo / Competencia</h2>
    <div class=row><button class="tg real chb" id=ch1>1</button><button class="tg chb" id=ch2>2</button><button class="tg chb" id=ch3>3</button></div>
    <small id=chTxt style="display:block;margin-top:8px"></small>
    <small style="display:block;margin-top:6px;color:#566">Rutas sugeridas y metas por desafío: fase 2 (requiere imagen cenital de la pista + coords de landmarks).</small>
  </div>
</div><!-- /tab-map -->

<div id=tab-qr style="display:none">
  <div class=card><h2>Cámara RAW — detección de QR</h2>
    <img id=rawqr style="width:100%;border-radius:4px;background:#000" alt="camara cruda">
    <div class=tele style="margin-top:12px">
      <div style="grid-column:1/3"><span class=k>QR leído (texto)</span> <b id=q_last class=mono>—</b></div>
      <div style="grid-column:1/3"><span class=k>Acción interpretada</span> <b id=q_act>—</b></div>
    </div>
    <small>Pon el QR <b>de frente</b>, que ocupe buena parte del cuadro y bien iluminado.
    Si aparece texto en «QR leído», la detección funciona.</small>
  </div>
</div><!-- /tab-qr -->

<div id=tab-health style="display:none">
  <div class=grid>
    <div class=card><h2>Salud del sistema (Raspberry Pi)</h2>
      <div class=gauge><div class=lab><span>CPU</span><b id=h_cpu>—</b></div><div class=bar><div class=fill id=h_cpu_b></div></div></div>
      <div class=gauge><div class=lab><span>Temperatura</span><b id=h_temp>—</b></div><div class=bar><div class=fill id=h_temp_b></div></div></div>
      <div class=gauge><div class=lab><span>RAM</span><b id=h_mem>—</b></div><div class=bar><div class=fill id=h_mem_b></div></div></div>
    </div>
    <div class=card><h2>Detalle</h2>
      <div class=tele>
        <div><span class=k>Frecuencia CPU</span> <b id=h_freq>—</b></div>
        <div><span class=k>Carga (1 min)</span> <b id=h_load>—</b></div>
        <div><span class=k>RAM usada</span> <b id=h_memmb>—</b></div>
        <div><span class=k>Uptime</span> <b id=h_up>—</b></div>
        <div style="grid-column:1/3"><span class=k>Throttle</span> <b id=h_thr>—</b></div>
      </div>
      <small style="display:block;margin-top:10px">Solo lectura de <span class=mono>/proc</span> y <span class=mono>vcgencmd</span>. No afecta el control ni el seguimiento.</small>
    </div>
  </div>
</div><!-- /tab-health -->

</main></div><!-- /mainwrap --></div><!-- /app -->

<script>
const $=id=>document.getElementById(id);
async function post(u,b){try{await fetch(u,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(b||{})});}catch(e){}}
// máscara
function tick(){$("mask").src="/mask.jpg?"+Date.now();}
setInterval(tick,120);tick();
// botones
$("bGo").onclick=()=>post("/start");
$("bStop").onclick=()=>post("/stop");
$("bEstop").onclick=()=>post("/estop");
let mode="sim";
$("bMode").onclick=()=>{mode=(mode==="sim")?"real":"sim";post("/mode",{mode});};
// velocidad
$("sp").oninput=e=>{const v=(e.target.value/100).toFixed(2);$("spv").textContent=v;post("/speed",{v:+v});};
// ruta / reset
$("bRoute").onclick=()=>{const c=$("route").value.split(",").map(s=>s.trim()).filter(Boolean);post("/route",{commands:c});};
$("bReset").onclick=()=>post("/reset");
// HSV sliders
const HN=[["hl","H min",179],["sl","S min",255],["vl","V min",255],["hu","H max",179],["su","S max",255],["vu","V max",255]];
let hv={},hbuilt=false;
function buildHSV(init){let h="";for(const[k,n,mx]of HN)h+=`<label>${n}<span id=v_${k}></span></label><input type=range id=${k} min=0 max=${mx}>`;$("hsvbox").innerHTML=h;
for(const[k]of HN){const el=$(k);el.value=hv[k];$("v_"+k).textContent=hv[k];el.oninput=e=>{hv[k]=+e.target.value;$("v_"+k).textContent=e.target.value;sendHSV();};}hbuilt=true;}
function sendHSV(){post("/hsv",{lower:[hv.hl,hv.sl,hv.vl],upper:[hv.hu,hv.su,hv.vu]});}
// volante + barras
function drawViz(v,w,ul,ur){const c=$("viz"),x=c.getContext("2d"),W=c.width,H=c.height;x.clearRect(0,0,W,H);
 // volante (arco que gira con ω)
 const cxp=110,cyp=95,R=55;x.strokeStyle="#2a2f3a";x.lineWidth=10;x.beginPath();x.arc(cxp,cyp,R,0,2*Math.PI);x.stroke();
 const ang=-Math.PI/2 - Math.max(-2.5,Math.min(2.5,w))/2.5*1.2;
 x.strokeStyle="#C51A4A";x.lineWidth=5;x.beginPath();x.moveTo(cxp,cyp);x.lineTo(cxp+R*Math.cos(ang),cyp+R*Math.sin(ang));x.stroke();
 x.fillStyle="#8a93a3";x.font="11px system-ui";x.textAlign="center";x.fillText("ω "+w.toFixed(2),cxp,cyp+R+18);
 // barras de rueda
 function bar(px,label,val){const bw=26,bh=110,by=20;x.fillStyle="#2a2f3a";x.fillRect(px,by,bw,bh);
  const mid=by+bh/2;const len=Math.max(-1,Math.min(1,val))*(bh/2);x.fillStyle=val>=0?"#33d17a":"#e0506a";
  x.fillRect(px,mid-(len>0?len:0),bw,Math.abs(len));x.strokeStyle="#566";x.beginPath();x.moveTo(px,mid);x.lineTo(px+bw,mid);x.stroke();
  x.fillStyle="#cfd6e0";x.textAlign="center";x.fillText(label,px+bw/2,by+bh+14);x.fillText(val.toFixed(2),px+bw/2,by-6);}
 bar(230,"L",ul);bar(300,"R",ur);
 x.fillStyle="#8a93a3";x.fillText("v "+v.toFixed(2),265,175);}
// poll de estado
async function poll(){let s;try{s=await (await fetch("/state")).json();$("dot").style.background="var(--ok)";}catch(e){$("dot").style.background="var(--bad)";return;}
 $("stb").textContent=s.state;$("stb").className="badge "+(s.state==="STOP_AT_RED"?"bad":s.state==="TURNING"?"warn":"on");
 $("armb").textContent=s.armed?"ARMADO":"DESARMADO";$("armb").className="badge "+(s.armed?"on":"");
 if(s.estop){$("armb").textContent="PARO";$("armb").className="badge bad";}
 mode=s.mode;$("modeb").textContent=s.mode.toUpperCase();$("modeb").className="badge "+(s.mode==="real"?"warn":"");
 $("bMode").textContent="Modo: "+s.mode.toUpperCase();$("bMode").className="tg"+(s.mode==="real"?" real":"");
 $("bGo").className="go"+(s.armed?" on":"");
 $("t_state").textContent=s.state+(s.action?" ("+s.action+")":"");$("t_fps").textContent=s.fps;
 $("t_v").textContent=s.v;$("t_w").textContent=s.omega;$("t_ul").textContent=s.u_l;$("t_ur").textContent=s.u_r;
 $("t_yp").textContent=(s.vision?s.vision.yellow_px:0);$("t_rp").textContent=s.red_px;
 if(s.motors){$("t_rpm").textContent=s.motors.left.rpm+" / "+s.motors.right.rpm;$("t_th").textContent=s.motors.odom.theta_deg+"°";$("t_i2c").textContent=s.motors.i2c_errors;}
 if(s.route){$("t_route").textContent="["+(s.route.completed)+"/"+(s.route.total)+"] "+(s.route.commands||[]).join(", ");}
 let qrtxt="—";
 if(s.state==="QR_ACTION"&&s.qr){qrtxt="id "+s.qr.id+" "+s.qr.accion+"/"+s.qr.tipo_luz+" ("+(s.qr_elapsed||0)+"s)";}
 else if(s.qr_last){qrtxt="último: "+s.qr_last;}
 $("t_qr").textContent=qrtxt;
 $("q_last").textContent=s.qr_last||"—";
 $("q_act").textContent=s.qr?("id "+s.qr.id+" · "+s.qr.accion+" · "+s.qr.tipo_luz+" · x"+(s.qr.repeticiones||1)):"—";
 if(s.hsv&&!hbuilt){hv={hl:s.hsv.lower[0],sl:s.hsv.lower[1],vl:s.hsv.lower[2],hu:s.hsv.upper[0],su:s.hsv.upper[1],vu:s.hsv.upper[2]};buildHSV();}
 updateMap(s);drawViz(s.v||0,s.omega||0,s.u_l||0,s.u_r||0);}
setInterval(poll,200);poll();
// ---- salud del sistema (Raspberry Pi) ----
async function pollHealth(){let h;try{h=await(await fetch("/health")).json();}catch(e){return;}
 const set=(id,v)=>{const e=$(id);if(e)e.textContent=v;};
 const fill=(id,pct,warn)=>{const e=$(id);if(!e)return;e.style.width=Math.max(0,Math.min(100,pct||0))+"%";e.style.background=warn?"#d9534f":"var(--ac)";};
 if(h.cpu_pct!=null){set("h_cpu",h.cpu_pct+"%");fill("h_cpu_b",h.cpu_pct,h.cpu_pct>90);}
 if(h.temp_c!=null){set("h_temp",h.temp_c+" °C");fill("h_temp_b",h.temp_c/85*100,h.temp_c>=75);}
 if(h.mem&&h.mem.used_pct!=null){set("h_mem",h.mem.used_pct+"%");fill("h_mem_b",h.mem.used_pct,h.mem.used_pct>90);
  set("h_memmb",h.mem.used_mb+" / "+h.mem.total_mb+" MB");}
 set("h_freq",h.freq_mhz!=null?h.freq_mhz+" MHz":"—");
 set("h_load",h.load1!=null?h.load1:"—");
 if(h.uptime_s!=null){const u=h.uptime_s,d=Math.floor(u/86400),hh=Math.floor(u%86400/3600),m=Math.floor(u%3600/60);
  set("h_up",(d?d+"d ":"")+hh+"h "+m+"m");}
 const t=h.throttle||{};let tw=[];
 if(t.undervolt_now)tw.push("bajo voltaje AHORA");if(t.throttled_now)tw.push("throttling AHORA");
 if(!tw.length){if(t.undervolt_ever)tw.push("bajo voltaje (histórico)");if(t.throttled_ever)tw.push("throttling (histórico)");}
 set("h_thr",tw.length?tw.join(" · "):"OK");
 const te=$("h_thr");if(te)te.style.color=(t.undervolt_now||t.throttled_now)?"#d9534f":(t.undervolt_ever||t.throttled_ever)?"#f0ad4e":"#5cb85c";}
setInterval(pollHealth,2000);pollHealth();
// ---- pestañas + control manual ----
let manual=false;
const TABTITLE={auto:"Autónomo",manual:"Mission Control",health:"Salud del sistema",hsv:"Calibrador HSV",map:"Mapa de la pista",qr:"QR / Cámara"};
const TABBTN={auto:"tbAuto",manual:"tbMan",health:"tbHealth",hsv:"tbHsv",map:"tbMap",qr:"tbQr"};
function showTab(w){
 for(const t of ["auto","manual","health","hsv","map","qr"]) $("tab-"+t).style.display=(w===t)?"":"none";
 for(const t in TABBTN) $(TABBTN[t]).className="navbtn"+(w===t?" active":"");
 $("ptitle").textContent=TABTITLE[w]||"";
 manual=(w==="manual");post("/manual_mode",{on:manual});
 if(manual){post("/stop");} else {post("/manual",{left:0,right:0});}}
$("tbAuto").onclick=()=>showTab("auto");$("tbMan").onclick=()=>showTab("manual");$("tbHealth").onclick=()=>showTab("health");$("tbHsv").onclick=()=>showTab("hsv");$("tbMap").onclick=()=>showTab("map");$("tbQr").onclick=()=>showTab("qr");
let mspeed=0.30;$("msp").oninput=e=>{mspeed=e.target.value/100;$("mspv").textContent=mspeed.toFixed(2);};
function mvec(d){const s=mspeed;if(d==="F")return[s,s];if(d==="B")return[-s,-s];if(d==="L")return[-s,s];if(d==="R")return[s,-s];return[0,0];}
let mheld=null,mka=null;
function mstart(d,btn){if(!manual||mheld===d)return;mstop();mheld=d;if(btn)btn.style.filter="brightness(1.7)";
 if(d==="S"){post("/manual",{left:0,right:0});return;}const v=mvec(d);post("/manual",{left:v[0],right:v[1]});
 mka=setInterval(()=>{const w=mvec(d);post("/manual",{left:w[0],right:w[1]});},150);}
function mstop(){if(mka){clearInterval(mka);mka=null;}document.querySelectorAll(".pad").forEach(b=>b.style.filter="");
 if(mheld&&mheld!=="S")post("/manual",{left:0,right:0});mheld=null;}
document.querySelectorAll(".pad").forEach(btn=>{const d=btn.dataset.dir;
 btn.addEventListener("pointerdown",e=>{e.preventDefault();mstart(d,btn);});
 btn.addEventListener("pointerup",e=>{e.preventDefault();mstop();});
 btn.addEventListener("pointerleave",()=>mstop());btn.addEventListener("pointercancel",()=>mstop());});
const MK={"w":"F","s":"B","a":"L","d":"R","arrowup":"F","arrowdown":"B","arrowleft":"L","arrowright":"R"," ":"S"};
addEventListener("keydown",e=>{if(!manual)return;const k=e.key.toLowerCase();if(k in MK){e.preventDefault();mstart(MK[k],document.querySelector('.pad[data-dir="'+MK[k]+'"]'));}});
addEventListener("keyup",e=>{if(!manual)return;const k=e.key.toLowerCase();if(k in MK){e.preventDefault();mstop();}});
addEventListener("blur",()=>{if(manual)mstop();});
setInterval(()=>{if(manual){const m=$("mask2");if(m)m.src="/mask.jpg?"+Date.now();}},150);
setInterval(()=>{if($("tab-qr").style.display!=="none"){$("rawqr").src="/raw.jpg?"+Date.now();}},150);
// ---- Calibrador HSV (muestrea la cámara en vivo) ----
const hView=$("hView"),hctx=hView.getContext("2d");
let hImg=null,hW=0,hH=0,hHS=[],hSS=[],hVS=[],hLast=null;
function rgb2hsv(r,g,b){r/=255;g/=255;b/=255;const mx=Math.max(r,g,b),mn=Math.min(r,g,b),d=mx-mn;let h=0;
 if(d){if(mx===r)h=((g-b)/d)%6;else if(mx===g)h=(b-r)/d+2;else h=(r-g)/d+4;h*=60;if(h<0)h+=360;}
 const s=mx===0?0:d/mx;let hh=Math.round(h/2)%180;if(hh<0)hh+=180;return[hh,Math.round(s*255),Math.round(mx*255)];}
function pctile(s,p){if(!s.length)return 0;const i=(p/100)*(s.length-1),lo=Math.floor(i),hi=Math.ceil(i);return lo===hi?s[lo]:s[lo]+(s[hi]-s[lo])*(i-lo);}
function hUpd(){$("hCount").textContent=hHS.length+" px";}
function hCapture(){const im=new Image();im.onload=()=>{hW=im.naturalWidth;hH=im.naturalHeight;hView.width=hW;hView.height=hH;
 hctx.drawImage(im,0,0);hImg=hctx.getImageData(0,0,hW,hH);hHS=[];hSS=[];hVS=[];hUpd();$("hOut").textContent="Clic sobre la línea amarilla en varios puntos.";};
 im.onerror=()=>{$("hOut").textContent="No hay frame (¿servicio activo en :8082?).";};im.src="/raw.jpg?"+Date.now();}
function hSample(ix,iy){if(!hImg)return;const rad=4,d=hImg.data;
 for(let y=iy-rad;y<=iy+rad;y++)for(let x=ix-rad;x<=ix+rad;x++){if(x<0||y<0||x>=hW||y>=hH)continue;const p=(y*hW+x)*4;
  const v=rgb2hsv(d[p],d[p+1],d[p+2]);hHS.push(v[0]);hSS.push(v[1]);hVS.push(v[2]);}
 hctx.strokeStyle="#00e0ff";hctx.lineWidth=2;hctx.beginPath();hctx.arc(ix,iy,rad+2,0,7);hctx.stroke();hUpd();}
hView.addEventListener("pointerdown",e=>{if(!hImg)return;const r=hView.getBoundingClientRect();
 hSample(Math.round((e.clientX-r.left)/r.width*hW),Math.round((e.clientY-r.top)/r.height*hH));});
function hCompute(){if(hHS.length<3){$("hOut").textContent="Muestrea más puntos (mín 3).";return;}
 const cov=+$("hCov").value,pLo=(100-cov)/2,pHi=100-pLo;
 const pH=Math.max(0,+$("hPadH").value||0),pS=Math.max(0,+$("hPadS").value||0),pV=Math.max(0,+$("hPadV").value||0);
 let sx=0,sy=0;for(const h of hHS){const a=h*Math.PI/90;sx+=Math.cos(a);sy+=Math.sin(a);}
 let mh=Math.atan2(sy,sx)*90/Math.PI;if(mh<0)mh+=180;
 const dv=hHS.map(h=>{let d=h-mh;while(d>90)d-=180;while(d<-90)d+=180;return d;}).sort((a,b)=>a-b);
 let h0=Math.round(mh+pctile(dv,pLo)-pH),h1=Math.round(mh+pctile(dv,pHi)+pH),wrap=false;
 if(h1-h0>=179){h0=0;h1=179;}else{h0=((h0%180)+180)%180;h1=((h1%180)+180)%180;wrap=h0>h1;}
 const cl=x=>Math.max(0,Math.min(255,Math.round(x)));
 const ss=hSS.slice().sort((a,b)=>a-b),vs=hVS.slice().sort((a,b)=>a-b);
 const s0=cl(pctile(ss,pLo)-pS),s1=cl(pctile(ss,pHi)+pS),v0=cl(pctile(vs,pLo)-pV),v1=cl(pctile(vs,pHi)+pV);
 hLast={lower:[h0,s0,v0],upper:[h1,s1,v1],wrap};
 let t="YELLOW_LOWER = ("+h0+", "+s0+", "+v0+")\nYELLOW_UPPER = ("+h1+", "+s1+", "+v1+")\n"+hHS.length+" px muestreados";
 if(wrap)t+="\nAviso: tono ENVUELVE (tipo rojo): usa dos rangos en config (RED_LOWER1/2). 'Aplicar' es para amarillo.";
 $("hOut").textContent=t;}
$("hCap").onclick=hCapture;
$("hClear").onclick=()=>{if(hImg)hctx.putImageData(hImg,0,0);hHS=[];hSS=[];hVS=[];hUpd();$("hOut").textContent="Puntos limpiados.";};
$("hCalc").onclick=hCompute;
$("hCov").oninput=e=>$("hCovV").textContent=e.target.value;
let hTarget="yellow";
function hSetTarget(t){hTarget=t;
 $("hPreYel").style.outline=t==="yellow"?"3px solid #fff":"";
 $("hPreRed").style.outline=t==="red"?"3px solid #fff":"";
 $("hApply").textContent="Aplicar al "+(t==="red"?"ROJO":"AMARILLO");}
$("hApply").onclick=()=>{if(!hLast){$("hOut").textContent="Primero Calcular.";return;}
 const lo=hLast.lower,hi=hLast.upper;
 if(hTarget==="red"){           // -> rangos del ROJO (intersecciones); el rojo envuelve H=0
  let r1l,r1u,r2l,r2u;
  if(hLast.wrap){r1l=[0,lo[1],lo[2]];r1u=[hi[0],hi[1],hi[2]];r2l=[lo[0],lo[1],lo[2]];r2u=[179,hi[1],hi[2]];}
  else{r1l=lo.slice();r1u=hi.slice();r2l=lo.slice();r2u=hi.slice();}
  post("/hsv_red",{ranges:[r1l,r1u,r2l,r2u]});
  $("hOut").textContent+="\nAplicado al ROJO (intersecciones)"+(hLast.wrap?" [doble rango]":"")+".";
 }else{                          // -> AMARILLO (línea del seguidor)
  if(hLast.wrap){$("hOut").textContent+="\n(el AMARILLO no debe envolver H=0; revisa el muestreo)";return;}
  post("/hsv",{lower:lo,upper:hi});$("hOut").textContent+="\nAplicado al AMARILLO (seguidor).";
 }};
$("hPreYel").onclick=()=>{hSetTarget("yellow");$("hPadH").value=5;$("hPadS").value=20;$("hPadV").value=30;$("hCov").value=95;$("hCovV").textContent=95;};
$("hPreRed").onclick=()=>{hSetTarget("red");$("hPadH").value=8;$("hPadS").value=15;$("hPadV").value=30;$("hCov").value=95;$("hCovV").textContent=95;};
hSetTarget("yellow");
// ---- Mapa: odometría = GPS, trazo virtual. SOLO LECTURA, no toca el control. ----
let mapTrail=[],mapMarks=[],mapPrev=null,mapOdom=null;
let calA=null,calB=null,calState=0,calPend=null,calT=null;            // calibración 2 puntos (odom->px imagen)
const cMul=(p,q)=>({x:p.x*q.x-p.y*q.y,y:p.x*q.y+p.y*q.x}),cAdd=(p,q)=>({x:p.x+q.x,y:p.y+q.y}),
 cSub=(p,q)=>({x:p.x-q.x,y:p.y-q.y}),cConj=p=>({x:p.x,y:-p.y}),
 cDiv=(p,q)=>{const d=q.x*q.x+q.y*q.y;return {x:(p.x*q.x+p.y*q.y)/d,y:(p.y*q.x-p.x*q.y)/d};};
const odom2px=p=>cAdd(cMul(calA,cConj({x:p.x,y:p.y})),calB);          // w = a·conj(z) + b (conj = y abajo en píxeles)
const trackImg=new Image();let trackReady=false;
trackImg.onload=()=>{trackReady=true;};trackImg.onerror=()=>{trackReady=false;};
trackImg.src="/track.png?"+Date.now();
try{const cc=JSON.parse(localStorage.getItem("mapCalib")||"null");if(cc&&cc.a){calA=cc.a;calB=cc.b;}}catch(e){}
const CHTXT={1:"D1 Alerta — al leer el QR de alerta: parpadea la luz trasera N×, vuelve a la base «I», espera y reanuda la ruta.",
 2:"D2 Trazabilidad — visita los QR en orden estricto (0→1-3→4→5), detente por zona y vuelve a la base «I».",
 3:"D3 Inspección — sigue el carril y clasifica aprobado/defectuoso con la cámara (desvía/registra según el QR)."};
function updateMap(s){
 const o=s.motors&&s.motors.odom;
 if(o){mapOdom=o;
  const last=mapTrail[mapTrail.length-1];
  if(!last||Math.hypot(o.x-last.x,o.y-last.y)>0.02){mapTrail.push({x:o.x,y:o.y});if(mapTrail.length>3000)mapTrail.shift();}
  if(s.state!==mapPrev){                                               // landmark en el flanco de subida del estado
   if(s.state==="STOP_AT_RED")mapMarks.push({x:o.x,y:o.y,k:"x",t:"cruce"});
   else if(s.state==="QR_ACTION"&&s.qr)mapMarks.push({x:o.x,y:o.y,k:"qr",t:"QR "+s.qr.id});
   else if(s.state==="AT_BASE")mapMarks.push({x:o.x,y:o.y,k:"base",t:"base I"});
   if(mapMarks.length>200)mapMarks.shift(); mapPrev=s.state;}}
 if(calState>0){drawCalMode();return;}                                // calibrando: muestra la imagen para clicar
 if(calA&&trackReady){drawMapCal(o||{x:0,y:0,theta_deg:0});return;}    // calibrado: pista de fondo + odom georreferenciada
 if(o)drawMap(o);}                                                     // si no, auto-encuadre sobre grilla
function drawMap(o){
 const c=$("map");if(!c)return;const x=c.getContext("2d"),W=c.width,H=c.height,pad=26;
 x.fillStyle="#0b0e13";x.fillRect(0,0,W,H);
 let xs=[0,o.x],ys=[0,o.y];                                           // auto-encuadre sobre trazo+marcas+origen+robot
 for(const p of mapTrail){xs.push(p.x);ys.push(p.y);} for(const m of mapMarks){xs.push(m.x);ys.push(m.y);}
 const minx=Math.min(...xs),maxx=Math.max(...xs),miny=Math.min(...ys),maxy=Math.max(...ys);
 const spanx=Math.max(0.5,maxx-minx),spany=Math.max(0.5,maxy-miny);
 const sc=Math.min((W-2*pad)/spanx,(H-2*pad)/spany);                  // escala única (no deforma)
 const midx=(minx+maxx)/2,midy=(miny+maxy)/2;
 const X=wx=>W/2+(wx-midx)*sc, Y=wy=>H/2-(wy-midy)*sc;                // y hacia arriba
 x.strokeStyle="#1a212b";x.lineWidth=1;                              // grilla cada 0.5 m
 for(let gx=Math.ceil(minx/0.5)*0.5;gx<=maxx+1e-6;gx+=0.5){x.beginPath();x.moveTo(X(gx),0);x.lineTo(X(gx),H);x.stroke();}
 for(let gy=Math.ceil(miny/0.5)*0.5;gy<=maxy+1e-6;gy+=0.5){x.beginPath();x.moveTo(0,Y(gy));x.lineTo(W,Y(gy));x.stroke();}
 x.font="10px system-ui";
 x.fillStyle="#4aa3ff";x.beginPath();x.arc(X(0),Y(0),5,0,7);x.fill();x.fillText("inicio",X(0)+7,Y(0)-7);
 if(mapTrail.length>1){x.strokeStyle="#C51A4A";x.lineWidth=2;x.beginPath();
  mapTrail.forEach((p,i)=>{const px=X(p.x),py=Y(p.y);i?x.lineTo(px,py):x.moveTo(px,py);});x.stroke();}
 for(const m of mapMarks){const px=X(m.x),py=Y(m.y);
  x.fillStyle=m.k==="qr"?"#33d17a":m.k==="base"?"#4aa3ff":"#e0506a";
  x.beginPath();x.arc(px,py,4,0,7);x.fill();x.fillStyle="#cfd6e0";x.fillText(m.t,px+6,py+3);}
 const rx=X(o.x),ry=Y(o.y),th=o.theta_deg*Math.PI/180;               // robot: punto + flecha de rumbo
 x.fillStyle="#fff";x.beginPath();x.arc(rx,ry,6,0,7);x.fill();
 x.strokeStyle="#e0506a";x.lineWidth=3;x.beginPath();x.moveTo(rx,ry);x.lineTo(rx+16*Math.cos(th),ry-16*Math.sin(th));x.stroke();
 x.fillStyle="#8a93a3";x.fillText("escala "+sc.toFixed(0)+" px/m · grilla 0.5 m",8,H-8);}
function imgFit(){const c=$("map"),W=c.width,H=c.height,iw=trackImg.naturalWidth,ih=trackImg.naturalHeight;
 const s=Math.min(W/iw,H/ih);return {s,ox:(W-iw*s)/2,oy:(H-ih*s)/2,iw,ih};}
function drawMapCal(o){                                               // pista de fondo + odom mapeada con calib
 const c=$("map"),x=c.getContext("2d"),W=c.width,H=c.height,F=imgFit();
 x.fillStyle="#0b0e13";x.fillRect(0,0,W,H);
 x.globalAlpha=(+$("mapOp").value)/100;x.drawImage(trackImg,F.ox,F.oy,F.iw*F.s,F.ih*F.s);x.globalAlpha=1;
 const P=p=>{const w=odom2px(p);return {x:F.ox+w.x*F.s,y:F.oy+w.y*F.s};};   // odom -> canvas
 if(mapTrail.length>1){x.strokeStyle="#C51A4A";x.lineWidth=2;x.beginPath();
  mapTrail.forEach((p,i)=>{const q=P(p);i?x.lineTo(q.x,q.y):x.moveTo(q.x,q.y);});x.stroke();}
 const I=P({x:0,y:0});x.fillStyle="#4aa3ff";x.beginPath();x.arc(I.x,I.y,5,0,7);x.fill();
 x.font="10px system-ui";
 for(const m of mapMarks){const q=P(m);x.fillStyle=m.k==="qr"?"#33d17a":m.k==="base"?"#4aa3ff":"#e0506a";
  x.beginPath();x.arc(q.x,q.y,4,0,7);x.fill();x.fillStyle="#fff";x.fillText(m.t,q.x+6,q.y+3);}
 const r=P(o),th=o.theta_deg*Math.PI/180,f=P({x:o.x+0.08*Math.cos(th),y:o.y+0.08*Math.sin(th)});
 x.fillStyle="#fff";x.beginPath();x.arc(r.x,r.y,6,0,7);x.fill();
 x.strokeStyle="#e0506a";x.lineWidth=3;x.beginPath();x.moveTo(r.x,r.y);x.lineTo(f.x,f.y);x.stroke();}
function drawCalMode(){                                               // muestra la imagen para clicar los 2 puntos
 const c=$("map"),x=c.getContext("2d"),W=c.width,H=c.height;x.fillStyle="#0b0e13";x.fillRect(0,0,W,H);
 if(!trackReady){x.fillStyle="#e0506a";x.font="13px system-ui";x.fillText("No hay image.png en el proyecto.",20,30);return;}
 const F=imgFit();calT=F;x.drawImage(trackImg,F.ox,F.oy,F.iw*F.s,F.ih*F.s);
 if(calPend){const q={x:F.ox+calPend.px.x*F.s,y:F.oy+calPend.px.y*F.s};
  x.fillStyle="#4aa3ff";x.beginPath();x.arc(q.x,q.y,6,0,7);x.fill();}}
$("map").addEventListener("pointerdown",e=>{
 if(calState===0||!calT)return;const c=$("map"),r=c.getBoundingClientRect();
 const cx=(e.clientX-r.left)/r.width*c.width,cy=(e.clientY-r.top)/r.height*c.height;
 const u=(cx-calT.ox)/calT.s,v=(cy-calT.oy)/calT.s;if(u<0||v<0||u>calT.iw||v>calT.ih)return;
 const od=mapOdom||{x:0,y:0};
 if(calState===1){calPend={odom:{x:od.x,y:od.y},px:{x:u,y:v}};calState=2;
  $("mapMsg").textContent="Punto 1 fijado («I»). Maneja el robot a un 2º landmark y, con el robot ahí, clic en ese punto de la pista.";}
 else if(calState===2){const zA=calPend.odom,zB={x:od.x,y:od.y},wA=calPend.px,wB={x:u,y:v};
  const dz=cConj(cSub(zB,zA));
  if(Math.hypot(dz.x,dz.y)<0.05){$("mapMsg").textContent="Los 2 puntos de odometría están muy juntos (<5 cm). Aleja el robot y reintenta.";return;}
  calA=cDiv(cSub(wB,wA),dz);calB=cSub(wA,cMul(calA,cConj(zA)));
  localStorage.setItem("mapCalib",JSON.stringify({a:calA,b:calB}));
  calState=0;calPend=null;$("mapMsg").textContent="Calibrado. La odometría cae sobre la pista real.";}});
$("bMapCal").onclick=()=>{if(!trackReady){$("mapMsg").textContent="No hay image.png que calibrar.";return;}
 calState=1;calPend=null;
 $("mapMsg").textContent="Pon el robot en «I», pulsa «Reset odom», y clic en la imagen sobre «I» (Punto de partida QR-00).";};
$("bMapCalClr").onclick=()=>{calA=calB=null;calState=0;calPend=null;localStorage.removeItem("mapCalib");
 $("mapMsg").textContent="Calibración borrada. Vista auto-encuadre sobre grilla.";};
$("bMapClr").onclick=()=>{mapTrail=[];mapMarks=[];mapPrev=null;};
for(const n of [1,2,3])$("ch"+n).onclick=()=>{document.querySelectorAll(".chb").forEach(b=>b.className="tg chb");$("ch"+n).className="tg real chb";$("chTxt").textContent=CHTXT[n];};
$("chTxt").textContent=CHTXT[1];
// ---- Mission Control: joystick on-screen (mezcla diferencial; solo actúa en modo REAL) ----
(function(){const c=$("jstick");if(!c)return;const x=c.getContext("2d"),W=c.width,H=c.height,cx=W/2,cy=H/2,R=W/2-26,KR=30;
 let drag=false,kx=0,ky=0,timer=null;
 function draw(){x.clearRect(0,0,W,H);x.fillStyle="#f5f5f5";x.strokeStyle="#ddd";x.lineWidth=2;
  x.beginPath();x.arc(cx,cy,R,0,7);x.fill();x.stroke();
  x.strokeStyle="#e8cdd6";x.beginPath();x.moveTo(cx-R,cy);x.lineTo(cx+R,cy);x.moveTo(cx,cy-R);x.lineTo(cx,cy+R);x.stroke();
  x.fillStyle=drag?"#C51A4A":"#9e1539";x.beginPath();x.arc(cx+kx,cy+ky,KR,0,7);x.fill();}
 draw();
 function send(){const nx=kx/R,ny=ky/R;let l=(-ny)+nx,r=(-ny)-nx;const m=Math.max(1,Math.abs(l),Math.abs(r));
  l=l/m*mspeed;r=r/m*mspeed;if(manual)post("/manual",{left:+l.toFixed(3),right:+r.toFixed(3)});}
 function at(e){const b=c.getBoundingClientRect();let dx=(e.clientX-b.left)/b.width*W-cx,dy=(e.clientY-b.top)/b.height*H-cy;
  const d=Math.hypot(dx,dy);if(d>R){dx=dx/d*R;dy=dy/d*R;}kx=dx;ky=dy;draw();}
 c.addEventListener("pointerdown",e=>{e.preventDefault();drag=true;at(e);send();if(!timer)timer=setInterval(send,150);try{c.setPointerCapture(e.pointerId);}catch(_){}});
 c.addEventListener("pointermove",e=>{if(drag){e.preventDefault();at(e);}});
 function release(){if(!drag)return;drag=false;kx=ky=0;draw();if(timer){clearInterval(timer);timer=null;}if(manual)post("/manual",{left:0,right:0});}
 c.addEventListener("pointerup",release);c.addEventListener("pointercancel",release);
 c.addEventListener("pointerleave",e=>{if(drag&&!e.buttons)release();});})();
</script></body></html>"""
