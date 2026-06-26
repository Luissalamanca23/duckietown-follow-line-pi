#!/usr/bin/env python3
"""
Detección de la línea central amarilla.

Porta VERBATIM la lógica del sistema Jetson que funcionaba
(packages/lane_follow/scripts/lane_follow.py, método cb_img):
  - recorta el tercio superior del frame (crop = [h//3, -1])
  - convierte a HSV y umbraliza el amarillo
  - toma el contorno de mayor área; si está demasiado abajo (y > 200),
    usa el segundo más grande
  - devuelve el bounding box (x, y, w, h) en coordenadas del frame recortado

El controlador (robot/controller.py) calcula el error cross-track a partir de
(x, y, w, h) usando el lookahead size_ratio. Aquí solo se hace percepción.
"""
import cv2
import numpy as np

from config import config


class YellowDetection:
    __slots__ = ("found", "x", "y", "w", "h", "yellow_px",
                 "frame_w", "frame_h", "crop_top", "contours", "chosen")

    def __init__(self, found=False, x=0, y=0, w=0, h=0, yellow_px=0,
                 frame_w=0, frame_h=0, crop_top=0, contours=None, chosen=None):
        self.found = found
        self.x, self.y, self.w, self.h = x, y, w, h
        self.yellow_px = yellow_px
        self.frame_w, self.frame_h = frame_w, frame_h
        self.crop_top = crop_top
        self.contours = contours or []
        self.chosen = chosen          # contorno elegido (para overlay de debug)

    @property
    def center_x(self):
        return self.frame_w // 2


class Vision:
    def __init__(self):
        self.lower = np.array(config.YELLOW_LOWER, dtype=np.uint8)
        self.upper = np.array(config.YELLOW_UPPER, dtype=np.uint8)
        self.crop_top_fraction = config.CROP_TOP_FRACTION
        self.y_too_close = config.Y_TOO_CLOSE
        self.min_area = config.YELLOW_DETECT_MIN_AREA
        # Phase 3: rojo (intersecciones) y amarillo estricto (giros)
        self.red_lower1 = np.array(config.RED_LOWER1, dtype=np.uint8)
        self.red_upper1 = np.array(config.RED_UPPER1, dtype=np.uint8)
        self.red_lower2 = np.array(config.RED_LOWER2, dtype=np.uint8)
        self.red_upper2 = np.array(config.RED_UPPER2, dtype=np.uint8)
        self.turn_yellow_lower = np.array(config.TURN_YELLOW_LOWER, dtype=np.uint8)
        self.turn_yellow_upper = np.array(config.TURN_YELLOW_UPPER, dtype=np.uint8)

    def set_hsv(self, lower, upper):
        """Actualiza los umbrales HSV de la línea amarilla en vivo (desde la web)."""
        self.lower = np.array(lower, dtype=np.uint8)
        self.upper = np.array(upper, dtype=np.uint8)

    def get_hsv(self):
        return (tuple(int(x) for x in self.lower), tuple(int(x) for x in self.upper))

    def set_red_hsv(self, lower1, upper1, lower2, upper2):
        """Actualiza los DOS rangos del rojo de intersección en vivo (desde la web).
        El rojo envuelve H=0 -> dos sub-rangos; si no envuelve, vienen iguales.
        Va SEPARADO de set_hsv (amarillo) para no pisar la línea del seguidor."""
        self.red_lower1 = np.array(lower1, dtype=np.uint8)
        self.red_upper1 = np.array(upper1, dtype=np.uint8)
        self.red_lower2 = np.array(lower2, dtype=np.uint8)
        self.red_upper2 = np.array(upper2, dtype=np.uint8)

    def get_red_hsv(self):
        return tuple(tuple(int(x) for x in a) for a in
                     (self.red_lower1, self.red_upper1, self.red_lower2, self.red_upper2))

    def yellow_mask(self, frame_bgr):
        """HSV + inRange sobre el frame recortado. Devuelve (mask, crop_top, cropped)."""
        h = frame_bgr.shape[0]
        crop_top = int(h * self.crop_top_fraction)
        cropped = frame_bgr[crop_top:, :]
        hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        return mask, crop_top, cropped

    def detect(self, frame_bgr):
        mask, crop_top, cropped = self.yellow_mask(frame_bgr)
        fh, fw = mask.shape
        yellow_px = int(cv2.countNonZero(mask))

        contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        if self.min_area > 0:
            contours = [c for c in contours if cv2.contourArea(c) >= self.min_area]
        if not contours:
            return YellowDetection(found=False, yellow_px=yellow_px,
                                   frame_w=fw, frame_h=fh, crop_top=crop_top,
                                   contours=[])

        largest = max(contours, key=cv2.contourArea)
        x, y, w, h = cv2.boundingRect(largest)
        chosen = largest

        # Ignorar la franja mayor si está demasiado cerca del robot (muy abajo)
        if y > self.y_too_close and len(contours) > 1:
            rest = [c for c in contours if c is not largest]
            largest2 = max(rest, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(largest2)
            chosen = largest2

        return YellowDetection(found=True, x=x, y=y, w=w, h=h, yellow_px=yellow_px,
                               frame_w=fw, frame_h=fh, crop_top=crop_top,
                               contours=contours, chosen=chosen)

    # ----------------- Phase 3: intersecciones y giros -----------------
    def measure_red_line(self, frame_bgr):
        """Píxeles de línea roja de intersección (porta measure_red_line).
        Mide en la banda media (RED_ROI), limpia con morfología 5x5 y EXIGE
        estructura horizontal (kernel 30x3, > RED_HORIZONTAL_MIN) para descartar
        objetos rojos sueltos. Devuelve 0 si no hay línea horizontal."""
        h = frame_bgr.shape[0]
        r0, r1 = config.RED_ROI
        roi = frame_bgr[int(h * r0):int(h * r1), :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(cv2.inRange(hsv, self.red_lower1, self.red_upper1),
                              cv2.inRange(hsv, self.red_lower2, self.red_upper2))
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        red_px = int(cv2.countNonZero(mask))

        hk = cv2.getStructuringElement(cv2.MORPH_RECT, (30, 3))
        horiz = cv2.morphologyEx(mask, cv2.MORPH_OPEN, hk)
        if int(cv2.countNonZero(horiz)) <= config.RED_HORIZONTAL_MIN:
            return 0
        return red_px

    def measure_red_tilt(self, frame_bgr):
        """Inclinación de la línea roja en la banda inferior: (meanY_izq - meanY_der)
        normalizado por el alto de la banda. ~0 = horizontal (robot recto/perpendicular).
        Devuelve None si no hay rojo suficiente a ambos lados."""
        h = frame_bgr.shape[0]
        r0, r1 = config.RED_ROI
        roi = frame_bgr[int(h * r0):int(h * r1), :]
        bh, bw = roi.shape[0], roi.shape[1]
        if bh < 2:
            return None
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(cv2.inRange(hsv, self.red_lower1, self.red_upper1),
                              cv2.inRange(hsv, self.red_lower2, self.red_upper2))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))
        ys, xs = np.where(mask > 0)
        if len(ys) < 50:
            return None
        mid = bw // 2
        left = ys[xs < mid]
        right = ys[xs >= mid]
        if len(left) < 20 or len(right) < 20:
            return None
        return (float(left.mean()) - float(right.mean())) / bh

    def red_mask(self, frame_bgr):
        """Máscara de rojo (limpia) de la banda RED_ROI + el offset y0 de la banda.
        Para visualizar la detección de rojo en el overlay."""
        h = frame_bgr.shape[0]
        r0, r1 = config.RED_ROI
        y0 = int(h * r0)
        roi = frame_bgr[y0:int(h * r1), :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(cv2.inRange(hsv, self.red_lower1, self.red_upper1),
                              cv2.inRange(hsv, self.red_lower2, self.red_upper2))
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask, y0

    def measure_yellow_for_turn(self, frame_bgr):
        """Píxeles de amarillo para decidir fin de giro (porta measure_yellow_for_turn).
        ROI media + rangos estrictos + morfología que engruesa la línea
        discontinua. Devuelve el conteo de píxeles."""
        h = frame_bgr.shape[0]
        r0, r1 = config.TURN_YELLOW_ROI
        roi = frame_bgr[int(h * r0):int(h * r1), :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.turn_yellow_lower, self.turn_yellow_upper)
        mask = cv2.GaussianBlur(mask, (5, 5), 0)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11)))
        mask = cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)),
                          iterations=1)
        return int(cv2.countNonZero(mask))
