# Hardware notes

## Target setup

| Component | Notes |
|---|---|
| Computer | Raspberry Pi 5 |
| Camera | Raspberry Pi camera supported by `picamera2`; tested with IMX708-style setup |
| Motor HAT | Duckietown DTHUT v3.15 |
| Motors | Differential drive with encoders |
| LEDs | RGB LEDs through PCA9685, optional |
| OLED | SSD1306 128x64 I2C, optional |
| Track | Duckietown-style yellow lane line + red intersection markers |

## I2C addresses used in code

| Device | Address | File |
|---|---:|---|
| Motor HAT PCA9685 | `0x60` | `drivers/duckie_motor.py` |
| LED PCA9685 | `0x40` | `robot/leds.py` |
| OLED SSD1306 | `0x3C` | `robot/oled.py` |

Check devices with:

```bash
sudo apt install -y i2c-tools
i2cdetect -y 1
```

## Camera ownership

Only one process can own the camera. Stop other streamers or control processes before running:

```bash
python3 main.py --dry-run
python3 -m tools.tune_hsv
```

## LED mapping

Default RGB mapping in `robot/leds.py`:

| LED | Channels `(R,G,B)` |
|---|---|
| `front_left` | `(0,1,2)` |
| `front_right` | `(6,7,8)` |
| `rear_right` | `(9,10,11)` |
| `rear_left` | `(12,13,14)` |

Test commands:

```bash
python3 -m tools.test_leds --all white
python3 -m tools.test_leds --led front_left --color red
python3 -m tools.test_leds --sweep
python3 -m tools.test_leds --off
```
