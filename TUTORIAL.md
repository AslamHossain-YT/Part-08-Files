# How the code works

This is the Part-08 code from the "Line Follower Robot Coding Tutorial" YouTube series — the same 8-sensor PID line follower as Part-07, with the code reorganized into separate files (`read_sensor.ino`, `PID_Controller.ino`, `motor.ino`, `Turns.ino`, `SensorCalibration.ino`) and dedicated sharp-turn handling added.

## Pins
| Role | Pin |
|---|---|
| Motor direction (right fwd/back, left fwd/back) | A2 / 4, 5 / 6 |
| Motor speed (PWM) | 3 (right), 9 (left) |
| Multiplexer select (S0–S3) | 11, 10, 8, 7 |
| Multiplexer shared analog pin | A7 |
| Button 1 / 2 / 3 | A0 / A5 / 12 |
| LED | 13 |

## Reading the sensors — `read_black_line()` (`read_sensor.ino`)
For each of the 8 sensors, `selectChannel(i)` sets the 4 multiplexer select pins to the binary form of `i`, routing that one sensor through to the shared analog pin (A7). Its raw value is compared to a per-sensor `Reference_ADC[i]` (from calibration) to decide line (1) vs floor (0) — `inverseON` can flip this. `sensorWight` is a weighted sum (`WeightValue` 10→80, left to right) and `sumOnSensor` counts sensors currently on the line; together they give the line's position.

## The PID loop — `PID_Controller()`
- `line_position = sensorWight / sumOnSensor`
- `error = center_position (45) - line_position`, `derivative = error - previous_error`
- each motor's speed is `base_speed ± (error*kp + derivative*kd)`.

## Sharp turns — `Turns.ino`
`turnLeft`/`turnRight` spin one motor forward and the other backward, continuously re-reading the sensors, until a specific off-center sensor sees the line again — handling junctions that smooth PID correction alone can't make. `distance()`/`distance_calibration()` drive both motors for a timed duration to cover a fixed measured distance (useful for things like crossing a gap in the line).

## Calibration — `SensorCalibration.ino`
The robot spins through 4 alternating sweeps recording each sensor's min/max seen value; the midpoint becomes `Reference_ADC[i]`, saved to EEPROM so it survives a reboot (`LoadCalibration()` restores it on boot).

## Controls — `loop()`
No OLED menu in this part yet — two buttons drive everything:
- **Button 1** → `calibrateSensor()`
- **Button 2** → `PID_Controller(base_speed, kp, kd)` (start line following)

## Tuning
Adjust `base_speed`, `kp`, `kd` at the top of the main `.ino`. Recalibrate (Button 1) whenever the track or lighting changes, before running line-follow mode (Button 2).
