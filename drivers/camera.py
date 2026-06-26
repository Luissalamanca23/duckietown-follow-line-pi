#!/usr/bin/env python3
"""
Cámara para visión por computador (IMX708 / Camera Module 3) en la Pi 5.

A diferencia de ~/camstream.py (que codifica MJPEG para el navegador), aquí
pedimos arrays crudos con picamera2.capture_array() para procesarlos con OpenCV.

OJO (gotchas del plan):
  - Solo UN proceso puede abrir la cámara: NO correr camstream.py/webcontrol.py
    a la vez que el seguidor.
  - picamera2 con formato "RGB888" suele entregar los bytes en orden BGR (igual
    que cv2). Si los colores salen invertidos, poner config.CAM_IS_BGR = False.
  - Si la imagen sale rotada respecto al suelo, ajustar config.CAMERA_ROTATION.
"""
import threading

import cv2

from picamera2 import Picamera2

from config import config

_ROTATIONS = {
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}


class Camera:
    def __init__(self, width=config.CAM_WIDTH, height=config.CAM_HEIGHT,
                 fps=config.CAM_FPS, rotation=config.CAMERA_ROTATION,
                 is_bgr=config.CAM_IS_BGR,
                 cap_width=config.CAM_QR_WIDTH, cap_height=config.CAM_QR_HEIGHT):
        self.rotation = rotation
        self.is_bgr = is_bgr
        self.out_size = (width, height)            # tamaño para el control (640×480)
        # captura en alto si CAM_QR_* es mayor; si no, igual que antes
        cap_width, cap_height = max(cap_width, width), max(cap_height, height)
        self._downscale = (cap_width, cap_height) != (width, height)
        self._last_full = None                     # último frame en ALTA res (para QR)
        self._lock = threading.Lock()
        self._picam = Picamera2()
        cfg = self._picam.create_video_configuration(
            main={"size": (cap_width, cap_height), "format": "RGB888"},
            controls={"FrameRate": fps})
        self._picam.configure(cfg)

    def start(self):
        self._picam.start()
        return self

    def capture(self):
        """Devuelve un frame BGR (numpy HxWx3) listo para cv2."""
        frame = self._picam.capture_array()
        if not self.is_bgr:
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        if self.rotation in _ROTATIONS:
            frame = cv2.rotate(frame, _ROTATIONS[self.rotation])
        if self._downscale:
            with self._lock:
                self._last_full = frame            # guarda el alta-res para el lector de QR
            return cv2.resize(frame, self.out_size, interpolation=cv2.INTER_AREA)
        return frame

    def capture_full(self):
        """Último frame en ALTA resolución (para decodificar QR densos). 640×480 si no hay downscale."""
        with self._lock:
            return self._last_full

    def close(self):
        try:
            self._picam.stop()
        except Exception:
            pass
        try:
            self._picam.close()
        except Exception:
            pass
