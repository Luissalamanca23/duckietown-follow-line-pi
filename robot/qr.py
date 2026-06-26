#!/usr/bin/env python3
"""
Detección de códigos QR (Phase 4). Porta la idea del sistema original:
el QR lleva un JSON que dispara una acción de luces; el robot se detiene,
ejecuta la acción durante 'tiempo_detencion' s y reanuda.

Formato del QR (JSON):
    {"id": 1, "accion": "encender_luces"|"parpadear_luces",
     "tipo_luz": "delantera"|"trasera"|"todas",
     "repeticiones": 3, "tiempo_detencion": 5}

QRDetector: decodifica un frame BGR (con preprocesado de respaldo) y parsea la acción.
QRWorker: hilo propio que muestrea el último frame y, ante un QR nuevo (con dedup
+ cooldown), llama on_action(accion). Va en su hilo para no frenar el lazo de control.
"""
import json
import time
import threading

import cv2

from pyzbar.pyzbar import decode as zbar_decode, ZBarSymbol

_FRONT = {"delantera", "delanteras", "frontal", "frontales", "front"}
_REAR = {"trasera", "traseras", "rear", "back"}
_ALL = {"todas", "all", "ambas"}


class QRDetector:
    def __init__(self):
        self._cv = cv2.QRCodeDetector()      # respaldo: mejor con QR inclinados/lejanos

    def decode(self, frame_bgr):
        """Devuelve el texto del primer QR, o None. pyzbar (gris/Otsu/CLAHE) y, si
        falla, el detector de OpenCV con upscale (QR chico/torcido de la pista)."""
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        for img in self._variants(gray):
            res = zbar_decode(img, symbols=[ZBarSymbol.QRCODE])
            if res:
                try:
                    return res[0].data.decode("utf-8", "ignore")
                except Exception:
                    pass
        for im in (gray, cv2.resize(gray, None, fx=2, fy=2,
                                    interpolation=cv2.INTER_CUBIC)):
            try:
                data, _pts, _ = self._cv.detectAndDecode(im)
            except cv2.error:
                data = ""
            if data:
                return data
        return None

    def _variants(self, gray):
        yield gray
        _, otsu = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        yield otsu
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
        _, co = cv2.threshold(clahe, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        yield co

    def parse(self, data):
        """JSON -> dict de acción normalizado, o None si no es válido."""
        try:
            d = json.loads(data)
        except Exception:
            return None
        if not isinstance(d, dict):
            return None
        # El QR oficial usa "qr_id" ("QR-05"); aceptamos "id" como alias legacy.
        qid = d.get("qr_id", d.get("id"))
        if qid is None:
            return None
        tipo = str(d.get("tipo_luz", "todas")).strip().lower()
        if tipo in _FRONT:
            tipo = "delantera"
        elif tipo in _REAR:
            tipo = "trasera"
        else:
            tipo = "todas"
        return {
            "id": qid,
            "qr_id": qid,
            "accion": str(d.get("accion", "encender_luces")).strip().lower(),
            "tipo_luz": tipo,
            "repeticiones": int(d.get("repeticiones", 1) or 1),
            "tiempo_detencion": float(d.get("tiempo_detencion", 5) or 5),
            # campos de los desafíos (los consume la máquina de estados / luces)
            "retornar_punto_partida": bool(d.get("retornar_punto_partida", False)),
            "nombre_punto": d.get("nombre_punto"),
            "tipo_alerta": d.get("tipo_alerta"),
            "resultado": d.get("resultado"),
        }


class QRWorker(threading.Thread):
    def __init__(self, get_frame, on_action, rate_hz=8.0, cooldown_s=4.0):
        super().__init__(daemon=True)
        self.get_frame = get_frame
        self.on_action = on_action
        self.period = 1.0 / rate_hz
        self.cooldown_s = cooldown_s
        self.det = QRDetector()
        self._running = True
        self._last = {}          # key de acción -> timestamp
        self.last_seen = None    # último texto crudo visto (para telemetría)

    def run(self):
        while self._running:
            frame = self.get_frame()
            if frame is not None:
                try:
                    data = self.det.decode(frame)
                except Exception:
                    data = None
                if data:
                    self.last_seen = data
                    act = self.det.parse(data)
                    if act:
                        key = f"{act['id']}:{act['accion']}:{act['tipo_luz']}"
                        now = time.time()
                        if now - self._last.get(key, -1e9) > self.cooldown_s:
                            self._last[key] = now
                            try:
                                self.on_action(act)
                            except Exception:
                                pass
            time.sleep(self.period)

    def stop(self):
        self._running = False
