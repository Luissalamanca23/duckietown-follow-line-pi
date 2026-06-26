#!/usr/bin/env python3
"""
Auto-check del flujo Desafío 1 (alerta -> retorno -> base "I" -> reanudar).

Maneja la máquina de estados con visión/PID falsos (sin hardware ni cámara) y
verifica las transiciones clave:
  - QR de alerta -> QR_ACTION que SOLO parpadea (no espera tiempo_detencion aquí).
  - al terminar -> conmuta a la ruta de retorno y returning=True.
  - marcador "I" estando de retorno -> AT_BASE, espera tiempo_detencion.
  - cumplida la espera -> restaura la ruta de inspección DONDE QUEDÓ y reanuda.
  - el marcador "I" sin estar de retorno se ignora.
  - un segundo QR de alerta durante el retorno se ignora (no re-conmuta ruta).

Correr:  python3 tools/test_d1_flow.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import config
from robot.route_manager import RouteManager
from robot.turn_controller import TurnController
from robot.state_machine import LineFollowerSM, State


class _Frame:
    shape = (480, 640, 3)        # solo lo usa el cálculo de ROI roja


FRAME = _Frame()


class _Det:
    found = True
    cx = 320


class FakeVision:
    """Siempre ve la amarilla, nunca ve rojo -> nunca cruza intersección."""
    def detect(self, frame):            return _Det()
    def measure_red_line(self, frame):  return 0
    def measure_yellow_for_turn(self, f): return 0
    def measure_red_tilt(self, frame):  return 0.0


class FakePID:
    curviness = 0.0
    def update(self, det, dt):  return 0.0
    def reset(self):            pass


ALERT = {"id": 1, "accion": "encender_luces", "tipo_luz": "trasera",
         "repeticiones": 3, "tiempo_detencion": 10, "retornar_punto_partida": True,
         "nombre_punto": None}
BASE = {"id": 99, "accion": "base", "tipo_luz": "todas", "repeticiones": 1,
        "tiempo_detencion": 0, "retornar_punto_partida": False, "nombre_punto": "I"}


def _sm(route_index=0):
    route = RouteManager(path=config.DEFAULT_ROUTE, loop=False)
    route.route_index = route_index          # simula progreso de inspección
    sm = LineFollowerSM(FakeVision(), FakePID(), None, route, TurnController())
    return sm, route


def test_full_cycle():
    sm, route = _sm(route_index=2)
    saved_idx, saved_name = route.route_index, route.route_name
    blink_hold = ALERT["repeticiones"] * config.QR_BLINK_PERIOD + 0.2

    # 1) alerta -> QR_ACTION
    sm.trigger_qr(dict(ALERT))
    sm.update(FRAME, 0.03, 0.0)
    assert sm.state is State.QR_ACTION, sm.state
    assert sm._return_after_qr is True

    # 2) a mitad del parpadeo sigue detenido en QR_ACTION
    sm.update(FRAME, 0.03, 1.0)
    assert sm.state is State.QR_ACTION, "no debe terminar antes del parpadeo"

    # 3) pasado el parpadeo (pero ANTES de tiempo_detencion=10) -> conmuta a retorno
    sm.update(FRAME, 0.03, blink_hold + 0.5)
    assert sm.state is State.FOLLOW_LINE, sm.state
    assert sm.returning is True, "debe quedar en modo retorno"
    assert route.route_name == "retorno_base", route.route_name
    assert sm.base_hold == 10.0, sm.base_hold      # los 10 s se reservan para la base

    # 4) marcador "I" estando de retorno -> AT_BASE
    sm.trigger_qr(dict(BASE))
    sm.update(FRAME, 0.03, 5.0)
    assert sm.state is State.AT_BASE, sm.state

    # 5) antes de cumplir la espera sigue detenido
    sm.update(FRAME, 0.03, 5.0 + 9.0)
    assert sm.state is State.AT_BASE, "debe esperar tiempo_detencion en la base"

    # 6) cumplida la espera -> restaura inspección DONDE QUEDÓ
    sm.update(FRAME, 0.03, 5.0 + 11.0)
    assert sm.state is State.FOLLOW_LINE, sm.state
    assert sm.returning is False
    assert route.route_name == saved_name, route.route_name
    assert route.route_index == saved_idx, (route.route_index, saved_idx)
    print("ok: ciclo completo alerta->retorno->base->reanudar")


def test_base_marker_ignored_when_not_returning():
    sm, route = _sm()
    sm.trigger_qr(dict(BASE))
    sm.update(FRAME, 0.03, 0.0)
    assert sm.state is State.FOLLOW_LINE, "marcador 'I' sin retorno se ignora"
    print("ok: marcador 'I' ignorado fuera de retorno")


def test_second_alert_ignored_while_returning():
    sm, route = _sm()
    blink_hold = ALERT["repeticiones"] * config.QR_BLINK_PERIOD + 0.2
    sm.trigger_qr(dict(ALERT))
    sm.update(FRAME, 0.03, 0.0)
    sm.update(FRAME, 0.03, blink_hold + 0.5)         # ya retornando
    assert sm.returning is True
    snap = sm.route._saved                            # snapshot de la ruta original
    sm.trigger_qr(dict(ALERT))                        # segunda alerta durante el retorno
    sm.update(FRAME, 0.03, blink_hold + 1.0)
    assert sm.state is State.FOLLOW_LINE, "2ª alerta no debe re-disparar QR_ACTION"
    assert sm.route._saved is snap, "no debe re-conmutar ruta (perdería el snapshot)"
    print("ok: 2ª alerta ignorada durante el retorno")


def test_push_and_load_idempotent():
    # 2º push NO debe pisar el snapshot original (perder la ruta de inspección).
    route = RouteManager(path=config.DEFAULT_ROUTE, loop=False)
    route.route_index = 1
    route.push_and_load(config.RETURN_ROUTE)
    route.push_and_load(config.RETURN_ROUTE)      # 2º push: debe ser no-op
    route.pop()
    assert route.route_name == "basic_route", route.route_name
    assert route.route_index == 1, route.route_index
    print("ok: push_and_load no pisa el snapshot (ruta de inspección a salvo)")


def test_qr_drained_mid_intersection():
    # Un QR leído a mitad del giro se DESCARTA, no dispara QR_ACTION luego.
    sm, route = _sm()
    sm.turn.start("straight", 0.0)
    sm.state = State.TURNING
    sm.trigger_qr(dict(ALERT))
    sm.update(FRAME, 0.03, 0.5)                   # mid-giro
    assert sm.state is State.TURNING, sm.state
    assert sm._pending_qr is None, "el QR mid-intersección debe descartarse"
    print("ok: QR mid-intersección descartado")


if __name__ == "__main__":
    test_full_cycle()
    test_base_marker_ignored_when_not_returning()
    test_second_alert_ignored_while_returning()
    test_push_and_load_idempotent()
    test_qr_drained_mid_intersection()
    print("\nTODO OK — flujo Desafío 1 verificado.")
