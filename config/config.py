#!/usr/bin/env python3
"""
Configuración central del seguidor de línea (Raspberry Pi 5, sistema propio).

Constantes portadas VERBATIM del sistema Jetson que funcionaba
(packages/lane_follow/scripts/lane_follow.py) + constantes de cinemática
del dts de Duckietown (config/kinematics.yaml).

Lo que casi seguro hay que RE-TUNEAR en la Pi (cámara IMX708 + luz del lab):
  - HSV amarillo (usar tools/tune_hsv.py)
  - GAIN / TRIM / K de cinemática (usar tools/calibrate_duty.py)
  - CAMERA_ROTATION (verificar orientación física en --dry-run)
"""
import os

_HERE = os.path.dirname(os.path.abspath(__file__))
KINEMATICS_YAML = os.path.join(_HERE, "kinematics.yaml")

# ----------------- Cámara -----------------
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FPS = 30                  # picamera2 capture_array; el control corre a ritmo de frame
# Orientación física de la cámara montada. El algoritmo asume la línea hacia
# ABAJO del frame. Si en --dry-run la imagen sale rotada, ajustar a 90/180/270.
CAMERA_ROTATION = 0           # grados, en sentido horario: 0 | 90 | 180 | 270
# Resolución ALTA solo para leer QR densos: la cámara captura en alto y el control
# usa una versión reducida a CAM_WIDTH×CAM_HEIGHT (no rompe el tuning en px a 640).
# El lector de QR usa el frame completo -> más píxeles por módulo -> decodifica QR
# complejos. SUBE (1920×1440) si aún no lee; pon =CAM_WIDTH/HEIGHT para desactivar.
CAM_QR_WIDTH = 1280
CAM_QR_HEIGHT = 960
# picamera2 entrega "RGB888" que en la práctica suele venir en orden BGR (igual
# que cv2). Si los colores salen invertidos (amarillo->azul), poner False.
CAM_IS_BGR = True

# ----------------- Visión: línea amarilla (VERBATIM del sistema que funcionaba) -----------------
# lane_follow.py: self.lower_bound / self.upper_bound
YELLOW_LOWER = (15, 27, 125)
YELLOW_UPPER = (36, 255, 255)
CROP_TOP_FRACTION = 1.0 / 3.0   # se descarta el tercio superior (crop = [h//3, -1])
Y_TOO_CLOSE = 200               # si el contorno mayor está muy abajo, usar el 2º
YELLOW_DETECT_MIN_AREA = 0      # área mínima de contorno para considerarlo válido (0 = cualquiera)

# ----------------- Control PID (VERBATIM: lane_follow.py) -----------------
KP, KI, KD = 1.0, 0.1, 0.05     # self.PID = [1.0, 0.1, 0.05]
SIZE_RATIO = 0.8                # lookahead: target_x = x + SIZE_RATIO * y
PIXEL_SCALE = 0.02              # scale_for_pixel_area
V_NOMINAL = 0.2                 # m/s, velocidad lineal constante (self.speed)
V_MIN = 0.05
OMEGA_MAX = 8.0                 # clamp de seguridad para omega (rad/s)

# Política cuando NO se ve la línea (sin contornos): "stop" mantiene parado y
# "petea" el watchdog; "coast" mantiene el último omega un instante.
NO_LINE_POLICY = "stop"

# Offset de carril: el robot circula a la DERECHA de la línea amarilla (carril
# derecho), dejándola a su izquierda. Positivo = más a la derecha; modesto para
# no perder la línea en curvas a la izquierda. En píxeles (ancho 640).
# Si en tu pista el efecto sale al revés, usa un valor negativo.
LANE_OFFSET_PX = 50      # punto neutro: a la DERECHA de la amarilla sin perderla en curvas
                         # a la izquierda. SUBE para correrlo más a la derecha; BAJA si en
                         # curva izquierda pierde la amarilla. Ref: 15≈sobre la línea, 90≈demasiado.

# Velocidad adaptativa + PID curva-aware. OFF por defecto: el seguimiento base
# ya funciona bien. curviness se mide del CAMBIO de la línea (no del offset),
# así NO se "piensa" en recta aunque circule a la derecha. Actívalos gradualmente.
ADAPTIVE_SPEED = False   # True para bajar velocidad en curva
CURVE_GAINS = False      # True para subir Kp / bajar Kd en curva
CURVE_RATE = 6.0         # rate de barrido de la línea que satura curviness a 1 (mayor = menos sensible)
V_CURVE_MIN = 0.17       # velocidad mínima en curva (si ADAPTIVE_SPEED)
KP_CURVE_MULT = 1.25     # Kp en curva (si CURVE_GAINS)
KD_CURVE_MULT = 0.85     # Kd en curva (si CURVE_GAINS)
KI_CURVE_MULT = 1.0
CURVINESS_EMA = 0.4      # suavizado de curviness (0..1; menor = más suave)

# ----------------- Bucle de control / seguridad -----------------
LOOP_HZ = 30.0                  # objetivo; en la práctica va a ritmo de cámara
WATCHDOG_S = 0.5                # si no llega drive() en este tiempo -> stop (de webcontrol.py)
MAX_DUTY = 0.5                  # tope de duty durante bring-up (subir tras calibrar)

# ----------------- Detección de rojo / intersecciones (Phase 3) -----------------
# Rangos duales: el rojo envuelve H=0 en HSV. VERBATIM del sistema que funcionaba.
RED_LOWER1 = (0, 120, 70)
RED_UPPER1 = (10, 255, 255)
RED_LOWER2 = (170, 120, 70)
RED_UPPER2 = (180, 255, 255)
RED_THRESHOLD = 4000            # se acerca a intersección (solo registra)
RED_STOP_THRESHOLD = 8000       # (legacy; ya no decide la parada, ver RED_STOP_FRACTION)
# Parar SOLO cuando el rojo cubre buena parte de la BANDA INFERIOR (robot ya encima).
RED_ROI = (0.78, 1.0)           # banda inferior donde se mide el rojo (frac. de alto)
RED_STOP_FRACTION = 0.55        # fracción de esa banda que debe ser roja para parar:
                                #   SUBE (0.6-0.7) si aún frena antes; BAJA si se pasa.
                                #   También SUBE RED_ROI[0] (0.78->0.85) para mirar más abajo.

# Enderezar (square-up) frente a la línea roja antes de girar: rota en el sitio
# hasta dejar la línea roja HORIZONTAL (robot perpendicular = recto, no chueco).
RED_ALIGN = True
RED_ALIGN_TOL = 0.05      # tilt normalizado bajo el cual ya está alineado
RED_ALIGN_OMEGA = 1.2     # rad/s máx al enderezar
RED_ALIGN_TIMEOUT = 1.8   # s máximo enderezando (seguridad)
RED_ALIGN_SIGN = 1        # si endereza al revés (gira hacia donde no es), ponlo en -1
RED_HORIZONTAL_MIN = 50         # mínimo de píxeles horizontales -> filtra objetos rojos

# Pipeline de amarillo durante el giro (más estricto; mide en ROI media).
# Con estos rangos se calibraron yellow_completion_threshold y los lockouts.
TURN_YELLOW_LOWER = (18, 50, 100)
TURN_YELLOW_UPPER = (32, 255, 255)
TURN_YELLOW_ROI = (0.5, 0.85)
YELLOW_COMPLETION_THRESHOLD = 1000   # px de amarillo para dar el giro por terminado

# Máquina de estados / intersecciones (frames asumen ~30 fps, como el original)
ENABLE_INTERSECTIONS = True     # main.py lo activa con --route; False = solo FOLLOW_LINE
STOP_DURATION = 2.0             # s detenido en la línea roja
COOLDOWN_DURATION = 40          # frames post-giro sin re-detectar rojo (x1.5 en 'left')

# Giro CONTROLADO por TIEMPO (no por re-detección brusca del amarillo).
# El robot se detiene en el rojo, lee la acción, ACELERA de forma controlada
# (rampa TURN_RAMP_S) y describe un ARCO de ~90° girando la rueda EXTERIOR más
# rápido (diferencial), durante 'duration' segundos. NO termina apenas re-ve el
# amarillo: solo puede reenganchar la línea pasada la fracción 'min_frac' del
# giro (cerca del final), evitando el corte abrupto.
#
#   v        = velocidad lineal del arco (m/s)
#   omega    = velocidad angular (rad/s). + = izquierda (CCW), - = derecha (CW).
#              omega * duration ≈ ángulo barrido (1.57 rad = 90°).
#   duration = segundos que dura el giro (right ~3 s; left más, arco mayor + cambio de carril).
#   min_frac = fracción del giro tras la cual SE PERMITE terminar al reenganchar amarillo.
# Ajuste fino: si gira de menos -> sube omega o duration; si se pasa -> bájalos.
# Valores DERIVADOS de la geometría OFICIAL de Duckietown (no tanteados):
#   tile=0.585 m, lane_width=0.21 m, white=0.048 m, yellow=0.024 m (op-manual
#   appearance spec) + cinemática dt-car-interface (baseline=0.10, v_bar=0.19 m/s).
#   offset centro-de-carril o = yellow/2 + lane/2 = 0.117 m
#   media calzada L = yellow/2 + lane + white = 0.270 m  (calzada 2L = 0.540 m)
#   Radio ideal RIGHT = o ≈ 0.117 m  (uso 0.13, algo más holgado para no clavar la esquina)
#   Radio ideal LEFT  = 2L - o ≈ 0.423 m  (uso 0.42; arco amplio que cruza al otro carril)
# Con v de giro y radio R:  omega = v / R ;  t(90°) ≈ (π/2)/omega + ramp/2.
#   RIGHT : v=0.17, R=0.13 -> omega=1.31, 90° en ~1.35 s (dur 1.5 con margen de patinaje)
#   LEFT  : el omega geométrico (0.40) NO gira: diferencial de ruedas mínimo que se come
#           el deadband del motor + slip + el HAT asimétrico (la rueda híbrida es la
#           exterior en el giro izq). Se sube a omega=1.0 (valor probado) -> radio ~0.16 m,
#           90° comandado ~1.7 s; con sub-rotación a lazo abierto -> dur 2.4 s y reengancha
#           la amarilla para no pasarse. (Arco más cerrado que el ideal, pero gira de verdad.)
#   STRAIGHT: cruza 1 baldosa (0.585 m) a v=0.19 -> ~3 s; reengancha amarilla antes (min_frac bajo)
TURN_TABLE = {
    "left":     {"v": 0.16, "omega": 1.00,  "duration": 2.4, "min_frac": 0.55},
    "right":    {"v": 0.17, "omega": -1.31, "duration": 1.5, "min_frac": 0.60},
    "straight": {"v": 0.19, "omega": 0.0,   "duration": 3.0, "min_frac": 0.35},
}
TURN_RAMP_S = 0.3               # s de aceleración controlada al iniciar el giro (evita el tirón)

# Ruta por defecto (config/routes/route_basic.json)
DEFAULT_ROUTE = os.path.join(_HERE, "routes", "route_basic.json")
ROUTE_LOOP = False              # al terminar la ruta, ¿reiniciarla? (False = recto)

# Ruta de RETORNO a la base "I" (Desafío 1). Al leer un QR de alerta
# (retornar_punto_partida=true) el robot conmuta a ESTA ruta y la sigue hasta
# detectar el QR físico de la base. El equipo mapea la secuencia de giros en el
# JSON; la PARADA real la dispara el marcador de "I" (ver QR_BASE_*), así que la
# secuencia solo necesita llevar el robot de vuelta sin pasarse — si llega al
# final antes de ver "I", cruza recto y sigue buscando el marcador.
RETURN_ROUTE = os.path.join(_HERE, "routes", "retorno_base.json")
# Retorno guiado por ODOMETRÍA (Desafío 1): en cada intersección del retorno,
# elige el giro que más apunta a la base (origen de odometría, 0,0) en vez de
# seguir la secuencia fija de retorno_base.json -> vuelve por el camino más corto.
# QR-00 sigue siendo el freno EXACTO (corrige la deriva del encoder al llegar).
# Requiere odometría razonable (tools/calibrate_odometry.py + verla en pestaña Mapa).
# Si la deriva es alta y elige mal, ponlo en False -> usa la ruta fija.
RETURN_USE_ODOMETRY = True
RETURN_ODOM_TURN_DEG = 45     # banda muerta de rumbo: |error| < esto -> recto
# Marcador físico de la base "I": un QR cuenta como "llegué a la base" si su
# nombre_punto == "I" (sin distinguir mayúsculas) o su accion está en este set.
# Encripta tu QR de la base como p.ej. {"id":99,"nombre_punto":"I","accion":"base"}.
# El set se mantiene ESTRECHO a propósito: valores genéricos ("inicio",
# "punto_partida") podrían chocar con un waypoint del Desafío 2 y cortar el
# retorno en el sitio equivocado. Prefiere identificar la base por nombre_punto.
QR_BASE_NOMBRE = "i"
QR_BASE_IDS = ("QR-00",)        # el QR físico de la base oficial (Punto de Partida/Base)
QR_BASE_ACCIONES = ("base", "llegada_base")

# ----------------- Luces (Phase 4, PCA9685 @ 0x40) -----------------
ENABLE_LEDS = True              # luces por estado en el seguidor (--no-leds para apagar)
LED_BLINK_HZ = 2.5              # frecuencia del intermitente en giros

# ----------------- Pantalla OLED 0.96" (SSD1306 128x64, I2C bus 1) -----------------
ENABLE_OLED = True              # muestra telemetría en la OLED del HAT (--no-oled para apagar)
OLED_BUS = 1                    # mismo bus I2C que motores (SMBus(1))
OLED_ADDR = 0x3C               # 0x3C típico; 0x3D si el módulo trae el jumper movido
OLED_HZ = 4.0                   # refresco de pantalla (Hz)
OLED_FONT_PX = 10               # tamaño de la fuente mono (10 -> caben 6 líneas en 128x64)

# ----------------- QR (Phase 4, pyzbar) -----------------
ENABLE_QR = True                # detección de QR en hilo propio (--no-qr para apagar)
QR_RATE_HZ = 8.0                # frecuencia de muestreo del detector de QR
QR_COOLDOWN_S = 4.0             # no re-disparar el mismo QR dentro de este tiempo
# Parpadeo de la acción QR: la competencia exige encender las luces EXACTAMENTE
# 'repeticiones' veces (3 trasera en alerta, 1 frontal en trazabilidad, etc.).
# Un parpadeo = periodo completo (mitad encendido, mitad apagado). El robot
# permanece detenido al menos tiempo_detencion y, si N parpadeos tardan más,
# hasta completarlos. Sube el periodo si los jueces no alcanzan a contarlos.
QR_BLINK_PERIOD = 0.8           # s por parpadeo (0.4 on / 0.4 off)


def load_kinematics(path=KINEMATICS_YAML):
    """Lee config/kinematics.yaml (flat key: value). Sin dependencia de PyYAML.

    'radius' es del camino de COMANDO (ficticio, lo absorben gain/k).
    'wheel_diameter' y 'baseline' son la geometría FÍSICA de la odometría
    (distancia y θ); se calibran con tools/calibrate_odometry.py.
    """
    defaults = {"baseline": 0.10, "radius": 0.0318, "gain": 1.0,
                "trim": 0.0, "k": 27.0, "limit": 1.0, "wheel_diameter": 0.066}
    try:
        with open(path) as f:
            for line in f:
                line = line.split("#", 1)[0].strip()
                if not line or ":" not in line:
                    continue
                key, val = line.split(":", 1)
                key = key.strip()
                if key in defaults:
                    defaults[key] = float(val.strip())
    except FileNotFoundError:
        pass
    return defaults


# Orden y comentario de cada clave al reescribir el YAML (única fuente de verdad).
_KIN_KEYS = ("baseline", "wheel_diameter", "radius", "gain", "trim", "k", "limit")
_KIN_NOTES = {
    "baseline": "m, separación entre ruedas (odometría θ + comando)",
    "wheel_diameter": "m, diámetro REAL de rueda (odometría distancia)",
    "radius": "m, radio del camino de COMANDO (ficticio, lo absorben gain/k)",
    "gain": "ganancia global de velocidad",
    "trim": "corrección de asimetría izquierda/derecha",
    "k": "escala de duty (duty = omega_rueda * (gain±trim)/k)",
    "limit": "saturación de duty [-limit, limit]",
}


def write_kinematics(params, path=KINEMATICS_YAML):
    """Reescribe config/kinematics.yaml preservando TODAS las claves.

    Parte de los valores actuales (load_kinematics) y solo sobre-escribe las que
    vengan en 'params'. Lo usan tools/calibrate_duty.py (gain/trim/k) y
    tools/calibrate_odometry.py (baseline/wheel_diameter) para no pisarse mutuamente.
    """
    p = {**load_kinematics(path), **params}
    with open(path, "w") as f:
        f.write("# Cinemática inversa + geometría de odometría. Re-calibrado por tools/.\n")
        for key in _KIN_KEYS:
            f.write(f"{key}: {p[key]:<8g} # {_KIN_NOTES[key]}\n")
