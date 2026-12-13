# Servo control

`servo.cpp` drives the three MG90S servos with LEDC PWM at 50 Hz. Pins, pulse limits
and angles come from `src/common/config.h`. LEDC timer 0 and channel 0 belong to the
camera clock, so servos use timer 1 and channels 1 to 3.

The servos get no signal until a key is pressed, see `../control/README.md`.

## Servo test

Power the servos from their own 5 V supply (3 A or more), never from the board's pins,
and connect the supply's ground to the board's ground. For the first run, take the arms
off the servos. Open the serial monitor and press `s`: all servos go to 90 degrees, then
each one moves to 100, 80 and 90, then all three together.
