# Balancing

`balance.cpp` turns the ball position into a platform tilt, once per camera frame.
`servo/ik_3rrs.h`, from the CAD package, turns that tilt into three servo angles.
The robot starts to balance as soon as it has power; no computer is needed. These keys in the
serial monitor (`pio device monitor`) change that:

| Key | Action |
|---|---|
| `s` | Servo test |
| `l` | Level the platform, also stops balancing |
| `x` | Tilt 4 degrees toward the camera pole |
| `b` | Balance |
| `1` `2` | kp down / up 10 % |
| `3` `4` | ki down / up 10 % |
| `5` `6` | kd down / up 10 % |
| `7` `8` | Camera exposure down / up |
| `c` | Tilt in a circle, one turn every 3 s |
| `q` `w` `e` | Raise arm 1 / 2 / 3 by one degree; `Q` `W` `E` lower it |

## First run, in this order

1. Arms off, press `s`: every servo must move.
2. While the servos hold 90 degrees, attach each Link2 pointing outward, 24 degrees above
   horizontal. If an arm goes down when its servo goes to 100 degrees, set its
   `SERVO_SIGN` in `servo/ik_3rrs.h` to -1.
   The teeth on the servo shaft will not allow exactly 24 degrees: use the closest tooth.
3. Press `l`. If the platform is not level, use `q` `w` `e` and copy the logged values to
   `SERVO_CENTER` in the same file.
4. Fix the camera, run `tools/get_image.py`, and set `PLATFORM_CENTER_X_PX`,
   `PLATFORM_CENTER_Y_PX` and `PLATFORM_RADIUS_PX` in `common/config.h`.
5. Put the ball in the middle and press `x`. It must roll toward the camera pole. The log
   shows its direction in the image as vX, vY. Set `CAMERA_ROTATION_DEG` to
   atan2(vY, vX) in degrees.
6. Press `b`. If the ball swings back and forth with growing swings, press `1`; if it
   overshoots, press `6`; if it rests away from the centre, press `4`.
7. Copy the gains from the log into `common/config.h`. They are lost on restart.

## Simulator

Open `tools/simulator/simulator.html` in a browser. It runs this code, the vision code and the
servo code on simulated hardware. After changing any of them, run `tools/simulator/build.sh`:
it checks every scenario and rebuilds the page. `build.sh delay` shows how much extra delay
the balancing survives, `build.sh gains` searches for better gains.
