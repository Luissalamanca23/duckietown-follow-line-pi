# Calibration guide

Calibration is robot-specific. Lighting, camera angle, wheel wear, battery level and track material all affect behavior.

## 1. Camera orientation and color order

Start without motors:

```bash
python3 main.py --dry-run --no-qr
```

Open the web UI at `http://<IP-de-la-Pi>:8082`.

Check:

- image is not rotated incorrectly,
- yellow line is actually detected as yellow,
- green overlay follows the line,
- robot does not need motors to validate vision.

If needed, adjust in `config/config.py`:

- `CAMERA_ROTATION`
- `CAM_IS_BGR`

## 2. HSV yellow tuning

```bash
python3 -m tools.tune_hsv
```

Open `http://<IP-de-la-Pi>:8083`, move sliders, then copy the selected bounds into:

```python
YELLOW_LOWER = (...)
YELLOW_UPPER = (...)
```

## 3. Red intersection tuning

Tune these values if the robot stops too early or too late on red markers:

- `RED_ROI`
- `RED_STOP_FRACTION`
- `RED_HORIZONTAL_MIN`
- `RED_ALIGN_*`

## 4. Kinematics / motor duty

Run only in a safe area:

```bash
python3 -m tools.calibrate_duty --duties 0.25 0.35 0.45 --write
```

The tool writes updated values to `config/kinematics.yaml`.

## 5. Route behavior

Routes live in `config/routes/*.json` and use commands:

```json
["straight", "left", "right"]
```

Run with:

```bash
python3 main.py --route config/routes/route_basic.json --loop-route
```
