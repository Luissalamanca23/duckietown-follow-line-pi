# Safety guide

This project can command real motors. Treat every test as a physical robot test, not just a software run.

## Pre-run checklist

- [ ] Robot is stable and wheels can spin freely for first test.
- [ ] Battery/power is safe and accessible.
- [ ] You know how to cut power immediately.
- [ ] No loose cables near wheels.
- [ ] Camera ribbon and I2C devices are connected firmly.
- [ ] No other process is using the camera.
- [ ] Start with `--dry-run`, `--no-motors`, or mode `SIM`.
- [ ] Start with low speed, for example `--speed 0.12`.

## Safe startup sequence

```bash
python3 main.py --dry-run --no-qr
# verify web overlay and line detection first

python3 main.py --speed 0.12 --no-qr
# use the web UI; it starts stopped / simulated by default
```

## Rules for contributors

- Do not remove watchdog behavior.
- Do not make REAL/armed mode the default.
- Do not increase `MAX_DUTY` or default speed without clear evidence.
- Any motor-control change should be tested with wheels in the air first.
- If an exception happens in the control loop, motors must stop or stay gated.
