#!/usr/bin/env python3
"""
Afinador HSV de la línea amarilla, headless, por HTTP (puerto 8083).

Abre la cámara, muestra el frame y la máscara en vivo con 6 sliders (H/S/V
lower y upper) y el conteo de píxeles. Cuando te guste, copia los valores
mostrados a YELLOW_LOWER / YELLOW_UPPER en config/config.py.

USO (no correr a la vez que main.py: la cámara es de un solo dueño):
    python3 -m tools.tune_hsv
    # abre http://<IP-de-la-Pi>:8083 desde el navegador
"""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np

from drivers.camera import Camera
from config import config

PORT = 8083
_lock = threading.Lock()
_vals = {"hl": config.YELLOW_LOWER[0], "sl": config.YELLOW_LOWER[1], "vl": config.YELLOW_LOWER[2],
         "hu": config.YELLOW_UPPER[0], "su": config.YELLOW_UPPER[1], "vu": config.YELLOW_UPPER[2]}
_latest = {"frame": None}


def _capture_loop(cam):
    while True:
        try:
            _latest["frame"] = cam.capture()
        except Exception:
            pass


def _mask_jpeg():
    frame = _latest["frame"]
    if frame is None:
        return None, 0
    ct = int(frame.shape[0] * config.CROP_TOP_FRACTION)
    cropped = frame[ct:, :]
    hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)
    with _lock:
        lo = np.array([_vals["hl"], _vals["sl"], _vals["vl"]], np.uint8)
        hi = np.array([_vals["hu"], _vals["su"], _vals["vu"]], np.uint8)
    mask = cv2.inRange(hsv, lo, hi)
    px = int(cv2.countNonZero(mask))
    masked = cv2.bitwise_and(cropped, cropped, mask=mask)
    combo = np.vstack([cropped, masked])
    ok, buf = cv2.imencode(".jpg", combo)
    return (buf.tobytes() if ok else None), px


PAGE = """<!DOCTYPE html><html><head><meta charset=utf-8><title>Tune HSV</title>
<style>body{background:#0e1116;color:#e6e6e6;font-family:system-ui;margin:0;padding:12px}
img{width:100%;max-width:520px;border-radius:8px;background:#000}
.row{display:flex;align-items:center;gap:8px;margin:4px 0;max-width:520px}
.row label{width:34px}input[type=range]{flex:1;accent-color:#ffd21e}
code{background:#1b212b;padding:6px;border-radius:6px;display:block;max-width:520px;margin-top:8px}</style>
</head><body><h3>Afinador HSV (:8083)</h3><img id=cam>
<div id=sl></div><code id=out></code>
<script>
const K=[['hl','H lo',179],['sl','S lo',255],['vl','V lo',255],['hu','H hi',179],['su','S hi',255],['vu','V hi',255]];
let V={};
function build(){let h='';for(const[k,n,mx]of K)h+=`<div class=row><label>${n}</label>
<input type=range id=${k} min=0 max=${mx}><span id=v_${k}></span></div>`;document.getElementById('sl').innerHTML=h;
for(const[k]of K){document.getElementById(k).addEventListener('input',e=>{V[k]=+e.target.value;
document.getElementById('v_'+k).textContent=e.target.value;set();});}}
async function set(){await fetch('/set?'+new URLSearchParams(V));render();}
function render(){document.getElementById('out').textContent=
`YELLOW_LOWER = (${V.hl}, ${V.sl}, ${V.vl})\\nYELLOW_UPPER = (${V.hu}, ${V.su}, ${V.vu})`;}
async function init(){let r=await fetch('/vals');V=await r.json();build();
for(const[k]of K){document.getElementById(k).value=V[k];document.getElementById('v_'+k).textContent=V[k];}render();}
function tick(){document.getElementById('cam').src='/preview.jpg?'+Date.now();}
init();setInterval(tick,150);tick();
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        b = body.encode() if isinstance(body, str) else body
        self.send_response(code); self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-cache"); self.end_headers()
        try:
            self.wfile.write(b)
        except Exception:
            pass

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/" or u.path.startswith("/index"):
            self._send(200, PAGE, "text/html; charset=utf-8")
        elif u.path == "/vals":
            with _lock:
                self._send(200, json.dumps(_vals), "application/json")
        elif u.path == "/set":
            q = parse_qs(u.query)
            with _lock:
                for k in _vals:
                    if k in q:
                        try:
                            _vals[k] = max(0, min(255, int(q[k][0])))
                        except ValueError:
                            pass
            self._send(200, "{}", "application/json")
        elif u.path == "/preview.jpg":
            jpg, px = _mask_jpeg()
            if jpg is None:
                self._send(503, "{}", "application/json")
            else:
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("X-Yellow-Px", str(px))
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("Cache-Control", "no-cache"); self.end_headers()
                try:
                    self.wfile.write(jpg)
                except Exception:
                    pass
        else:
            self._send(404, "{}", "application/json")


def main():
    cam = Camera().start()
    threading.Thread(target=_capture_loop, args=(cam,), daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), H)
    print(f"Afinador HSV en http://<IP-de-la-Pi>:{PORT}")
    try:
        srv.serve_forever()
    finally:
        cam.close()


if __name__ == "__main__":
    main()
