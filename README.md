# Self-balancing line follower (ESP32)

A two-wheeled inverted pendulum that balances and follows a line around a 3.96 m track with a 15° ramp. The course requirement was 0.21 m/s average without falling.

**Result:** 8 laps in a row without a fall at 0.212 m/s average, best lap 19.2 s. A safer configuration did 24 laps without a fall at about 0.208 m/s.

![8 laps](docs/img/run_8_laps.png)

*Run 174, 8 laps. From top: desired and measured speed, line-tracking error θ, body tilt α (the bumps are the ramp, once per lap), and speed and voltage of each wheel.*

## Hardware

ESP32 (ESP-IDF, FreeRTOS), BMI160 IMU, two DC gear motors with quadrature encoders, TCRT5000 line sensors, H-bridge, Li-ion pack.

## Control

The control loop runs at 100 Hz:

- **Tilt estimate:** complementary filter fusing the accelerometer angle with the gyro rate.
- **Balance:** state feedback on tilt, tilt rate, wheel position and speed error, with an integral term on speed.
- **Steering:** proportional on the line error, added differentially to both wheels.

The starting firmware (drivers and the WiFi/TCP link to the PC) came from the course. My work was getting it to climb the ramp at the required speed:

- **Balance has priority over steering.** The steering correction is capped at 6 V, so the motors always have voltage left to keep it upright. Before, one wheel saturated on the crest and the robot fell forward.
- **Anti-windup** on the speed integral, clamped to 40 % of the output.
- **Gyro rate fed directly** to the controller instead of differentiating the filtered angle, which was too noisy at the crest.
- **Speed profile tied to position on the track.** Distance from the encoders tells the robot where it is. It eases off before the crest, adds feedforward at the foot of the ramp and on the way down, and recovers speed on the flat.
- **Iterative learning between laps.** A per-segment correction map adjusts the profile where the previous lap went wrong. Once it converged it was frozen and embedded in the firmware.

## Tuning workflow

Reflashing meant taking the ESP32 out of the robot, so tuning was done live:

- A Bluetooth build of the firmware (`-DCOMUNICACION_BT`) streams 10 values per cycle and accepts new gains without reflashing.
- `tools/tuning.py` arms and starts the robot, sends gains from `ganancias.json`, records every run and updates the learning map.
- `tools/plot_run.py` turns a recorded run into the plots above.

Each change was tested one at a time over about 180 recorded runs.

## Build

```
cd firmware
idf.py build flash                    # WiFi, works with the course's PC program
idf.py -B build_bt -D SDKCONFIG=sdkconfig.bt -D COMUNICACION_BT=1 build flash   # Bluetooth, for tuning.py
python3 tools/tuning.py
```

## License

MIT
