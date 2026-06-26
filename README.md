# Duckietown Follow Line Pi

[![CI](https://github.com/Luissalamanca23/duckietown-follow-line-pi/actions/workflows/ci.yml/badge.svg)](https://github.com/Luissalamanca23/duckietown-follow-line-pi/actions/workflows/ci.yml)

Seguidor de línea para un robot tipo **Duckiebot** usando **Raspberry Pi 5** y la placa **Duckietown DTHUT v3.15**, escrito en **Python puro**: sin ROS, sin `dts`, y pensado para correr directo sobre el hardware.

El proyecto nació para una competencia Duckietown en Puerto Montt, Chile. La idea de esta versión pública es que otras personas puedan estudiar el código, probarlo, hacer forks y enviar Pull Requests para mejorar el seguidor, la documentación y las herramientas de calibración.

![Mapa de prueba Duckietown con puntos QR](image.png)

## ¿Qué hace?

- Sigue una línea amarilla con visión HSV + PID.
- Controla motores y encoders mediante el HAT DTHUT v3.15.
- Muestra una interfaz web local para telemetría, modo SIM/REAL y ajuste de HSV.
- Detecta líneas rojas para intersecciones.
- Ejecuta rutas desde JSON (`straight`, `left`, `right`).
- Controla LEDs RGB por estado del robot.
- Soporta OLED SSD1306 opcional para telemetría básica.
- Lee QR opcionalmente para acciones de competencia y retorno a base.

## Estado del proyecto

| Área | Estado |
|---|---|
| Seguimiento de línea amarilla | Implementado |
| Web de control y debug | Implementado |
| Afinador HSV en vivo | Implementado |
| Intersecciones con línea roja | Implementado |
| Rutas JSON | Implementado |
| LEDs RGB | Implementado |
| OLED | Implementado |
| QR / retorno a base | En desarrollo activo |
| Empaquetado instalable | Pendiente |
| Simulación/CI completa sin hardware | Parcial |

## Seguridad primero

Este repositorio controla motores reales. Antes de probar cualquier cambio:

1. **Levanta las ruedas del robot.**
2. Parte en modo `SIM` o `--dry-run`.
3. Usa velocidades bajas.
4. Ten acceso físico al interruptor/corte de energía.
5. No corras dos procesos que usen la cámara al mismo tiempo.

Ver también: [`docs/SAFETY.md`](docs/SAFETY.md).

## Hardware objetivo

- Raspberry Pi 5.
- Cámara Raspberry Pi / IMX708 o compatible con `picamera2`.
- HAT Duckietown DTHUT v3.15.
- Motores DC con encoders.
- LEDs RGB conectados a PCA9685 opcional.
- Pantalla OLED SSD1306 opcional.
- Pista Duckietown con línea amarilla, líneas rojas y marcadores QR.

Más detalle: [`docs/HARDWARE.md`](docs/HARDWARE.md).

## Instalación en Raspberry Pi OS / Debian

> Recomendado: instalar OpenCV, Picamera2 y GPIO desde `apt`, no desde `pip`, para evitar conflictos con el stack de Raspberry Pi.

```bash
sudo apt update
sudo apt install -y \
  git \
  python3-opencv \
  python3-picamera2 \
  python3-smbus2 \
  python3-lgpio \
  python3-pil

# clonar la versión pública
git clone https://github.com/Luissalamanca23/duckietown-follow-line-pi.git
cd duckietown-follow-line-pi
```

### Dependencias opcionales

El lector QR usa `pyzbar`. Si no lo tienes instalado, puedes correr el robot con `--no-qr` mientras preparas esa dependencia:

```bash
python3 main.py --dry-run --no-qr
```

## Verificación rápida sin hardware

Estas pruebas no mueven motores ni requieren cámara:

```bash
python3 -m compileall .
python3 tools/test_d1_flow.py
```

También puedes usar:

```bash
make test
```

## Uso básico

```bash
# 1) Visión/control sin motores: seguro para revisar detección y web
python3 main.py --dry-run --no-qr

# 2) Afinar HSV amarillo en vivo
python3 -m tools.tune_hsv
# abre http://<IP-de-la-Pi>:8083

# 3) Calibrar duty/velocidad de motores, con ruedas en el suelo y espacio seguro
python3 -m tools.calibrate_duty --duties 0.25 0.35 0.45 --write

# 4) Ejecutar con web de control; parte detenido y en modo SIM por seguridad
python3 main.py --speed 0.12 --no-qr
# abre http://<IP-de-la-Pi>:8082
```

Para intersecciones y rutas:

```bash
python3 main.py --route config/routes/route_basic.json --loop-route
python3 main.py --no-intersections       # solo seguimiento de línea
python3 main.py --no-leds                # sin luces
python3 main.py --no-oled                # sin pantalla OLED
python3 main.py --no-motors              # nunca instancia motores
```

## Estructura del repositorio

```text
.
├── main.py                    # lazo principal cámara -> visión -> control -> motores/web
├── webapp.py                  # interfaz web local en :8082
├── config/                    # constantes, cinemática, rutas y maniobras
├── drivers/                   # cámara y driver del HAT/motores
├── robot/                     # visión, PID, cinemática, estado, QR, luces, OLED
├── tools/                     # calibración, pruebas y utilidades de tuning
├── qr_tests/                  # QR de prueba para acciones de luces
└── docs/                      # documentación pública del proyecto
```

## Flujo de colaboración

La forma recomendada de colaborar es con **fork + Pull Request**:

1. Haz fork del repo en GitHub.
2. Clona tu fork:

   ```bash
   git clone https://github.com/<tu-usuario>/duckietown-follow-line-pi.git
   cd duckietown-follow-line-pi
   ```

3. Crea una rama descriptiva:

   ```bash
   git checkout -b fix/descripcion-corta
   # o
   git checkout -b feat/descripcion-corta
   # o
   git checkout -b docs/descripcion-corta
   ```

4. Haz cambios pequeños y enfocados.
5. Corre las verificaciones:

   ```bash
   make test
   ```

6. Sube tu rama y abre un Pull Request hacia `main`.
7. En el PR explica:
   - qué cambiaste,
   - por qué,
   - cómo lo probaste,
   - si requiere hardware real,
   - fotos/videos/logs si aplica.

Guía completa: [`CONTRIBUTING.md`](CONTRIBUTING.md).

## Ideas para contribuir

- Mejorar documentación de calibración en distintas pistas/luces.
- Agregar pruebas unitarias para visión/control sin hardware.
- Separar una capa de simulación para desarrollar sin Raspberry Pi.
- Mejorar detección de intersecciones y recuperación cuando se pierde la línea.
- Crear scripts de instalación más robustos para Raspberry Pi OS.
- Mejorar UI web y telemetría.
- Documentar montajes alternativos de cámara/LEDs.

## Notas sobre archivos de competencia

Esta versión pública **no incluye PDFs internos ni bases de competencia** que puedan tener distribución limitada. El código y la documentación pública sí describen el comportamiento necesario para que otros puedan colaborar.

## Créditos

Proyecto desarrollado por **Luis Salamanca** para experimentación y competencia con Duckietown en Raspberry Pi.

Este proyecto se inspira en conceptos de Duckietown: seguimiento de carril, cinemática diferencial, pistas con líneas de color y comportamiento por intersecciones/QR. Ver [`ACKNOWLEDGEMENTS.md`](ACKNOWLEDGEMENTS.md).

## Licencia

Código publicado bajo licencia MIT, salvo que un archivo indique otra cosa. Ver [`LICENSE`](LICENSE).
