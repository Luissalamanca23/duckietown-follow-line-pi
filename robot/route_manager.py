#!/usr/bin/env python3
"""
Gestor de rutas de intersección. Portado de packages/lane_follow/src/route_manager.py
quitando ROS/rospkg: carga el JSON por RUTA DE ARCHIVO.

Formato del JSON (config/routes/*.json):
    {"route_name": "...", "description": "...",
     "commands": ["straight", "right", "right", "straight"]}

Comandos válidos: straight | left | right  (ver config.TURN_TABLE).
"""
import json

from config import config


class RouteManager:
    def __init__(self, path=config.DEFAULT_ROUTE, loop=config.ROUTE_LOOP):
        self.path = path
        self.loop = loop
        self.route = []
        self.route_index = 0
        self.route_name = "unknown"
        self.route_description = ""
        self._saved = None          # snapshot de la ruta original (Desafío 1)
        self.load_route()

    def load_route(self):
        try:
            with open(self.path) as f:
                data = json.load(f)
            self.route = [c.strip().lower() for c in data["commands"]]
            self.route_name = data.get("route_name", "unknown")
            self.route_description = data.get("description", "")
            print(f"[RouteManager] Ruta '{self.route_name}': {self.route}")
        except Exception as e:
            self.route = ["straight", "right", "straight"]
            self.route_name = "emergency_route"
            print(f"[RouteManager] Error cargando ruta ({e}); usando {self.route}")

    def get_next_action(self):
        """Próxima acción sin consumirla (None si la ruta terminó y no hay loop)."""
        if not self.route:
            return None
        if self.route_index >= len(self.route):
            return self.route[0] if self.loop else None
        return self.route[self.route_index]

    def advance(self):
        if not self.route:
            return
        self.route_index += 1
        if self.loop and self.route_index >= len(self.route):
            self.route_index = 0

    def is_complete(self):
        return (not self.loop) and (not self.route or self.route_index >= len(self.route))

    def progress(self):
        total = len(self.route)
        done = min(self.route_index, total)
        return {"completed": done, "total": total,
                "remaining": max(0, total - done)}

    def reset(self):
        self.route_index = 0

    def push_and_load(self, path):
        """Desafío 1: guarda la ruta actual (incl. su posición) y carga otra
        (la de retorno). pop() la restaura para reanudar donde se interrumpió.
        Si ya hay un snapshot guardado, NO lo pisa: perder la ruta original sería
        irreversible (no se podría reanudar la inspección). El 2º push se ignora."""
        if self._saved is not None:
            return
        self._saved = (self.route, self.route_index, self.route_name,
                       self.path, self.loop)
        self.path = path
        self.loop = False           # la base se detecta por QR, no por loop
        self.load_route()

    def pop(self):
        """Restaura la ruta original en el índice donde se interrumpió."""
        if self._saved is None:
            return
        (self.route, self.route_index, self.route_name,
         self.path, self.loop) = self._saved
        self._saved = None

    def set_commands(self, cmds):
        """Reemplaza la ruta en vivo (desde la web) y la reinicia."""
        valid = {"straight", "left", "right"}
        self.route = [c.strip().lower() for c in cmds
                      if str(c).strip().lower() in valid]
        self.route_index = 0
        self.route_name = "custom"
