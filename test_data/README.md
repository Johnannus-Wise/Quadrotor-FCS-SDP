# Bench test data

Results from ground tests of the flight controller, recorded from April to June 2026. None of these are flight tests. Each workbook holds the raw samples, logged about once a second, with statistics and charts.

> **These results predate the current firmware.** Commit `e1c8431` changed the loop timing, the accelerometer filter and the motor output code. The tests need repeating before the numbers can be taken as current.

## Summary

| Test | Workbook | Result |
| --- | --- | --- |
| Stationary drift | [`drone_drift_analysis.xlsx`](drone_drift_analysis.xlsx) | Attitude steady; altitude drifted −0.63 m in 10 minutes |
| Altitude accuracy | [`altitude_hysteresis_analysis.xlsx`](altitude_hysteresis_analysis.xlsx) | 71 cm down and 74 cm up, for a real height of 75 cm |
| Attitude accuracy | [`attitude_hysteresis_analysis.xlsx`](attitude_hysteresis_analysis.xlsx) | Pitch within 0.6° and roll within 2.2° at ±90° |
| Vibration tolerance | [`vibration_tolerance_report v3.xlsx`](vibration_tolerance_report%20v3.xlsx) | All readings within limits at 31% throttle |
| Control response | [`control_algorithm_analysis.xlsx`](control_algorithm_analysis.xlsx) | Correct motors sped up for every full stick command |
| Early drift test | [`flight_drift_analysis.xlsx`](flight_drift_analysis.xlsx) | Superseded by the stationary drift test |

## Tests

### Stationary drift

The quadrotor sat still for 10 minutes (601 samples).

- **Attitude:** after the first minute, pitch held at 0.68° and roll at −0.67°, each with a standard deviation under 0.01°. The workbook attributes the constant offset to IMU mounting.
- **Altitude:** the reading fell from 0 to −0.63 m while the barometer warmed from 33.5 to 34.4 °C. The workbook attributes the drift mainly to this warming.

### Altitude accuracy

The quadrotor was moved from a table to the ground, 75 cm lower, and back. The limit was 75 ± 10 cm.

| Move | Measured |
| --- | --- |
| Table to ground | 71.3 cm |
| Ground to table | 73.8 cm |
| Difference on return to the table | 2.5 cm |

Both moves are within the limit. **The workbook shows "FAIL" for both because of a formula error:** cells E7 and E8 of the "Stage Analysis" sheet convert to centimetres a second time.

### Attitude accuracy

The frame was laid flat, on each of its four sides, then flat again (287 samples).

| Position | Expected | Measured | Error |
| --- | --- | --- | --- |
| Right side (roll) | 90° | 87.83° | 2.17° |
| Left side (roll) | −90° | −87.89° | 2.11° |
| Back side (pitch) | 90° | 89.46° | 0.54° |
| Front side (pitch) | −90° | −89.86° | 0.14° |

Back on the flat surface, roll differed from its starting value by 0.83° and pitch by 0.75°, inside the 1° limit for hysteresis. Pitch is not meaningful while roll is near ±90°, because of gimbal lock.

### Vibration tolerance

The motors ran at 31% throttle for 66 of the 90 samples. Pitch and roll deviations are measured from the readings before motor start, and altitude from zero.

| Reading | Limit | Largest deviation |
| --- | --- | --- |
| Pitch | 3° | 2.37° |
| Roll | 3° | 1.08° |
| Altitude | 1 m | 0.24 m |

Average pitch moved from 0.63° at idle to 2.10° with the motors running. [`vibration_tolerance_report.xlsx`](vibration_tolerance_report.xlsx) is an earlier version of the same report, with the same data and different charts.

### Control response

Roll and pitch commands of up to ±10° were given while the frame stayed nearly still, and the four motor outputs were recorded (51 samples).

| Command | Expected response | Samples correct |
| --- | --- | --- |
| Roll +10° | Left motors faster | 10 of 10 |
| Roll −10° | Right motors faster | 10 of 10 |
| Pitch +10° | Front motors faster | 10 of 10 |
| Pitch −10° | Rear motors faster | 10 of 10 |

The pitch +10° row includes one sample at 9°. One more sample, taken at 2° while the stick was moving between commands, is not counted.

This test checks the response to the stick only. It does not show that the controller corrects a tilt.

### Early drift test

A 10-minute recording from April 2026, made with an earlier complementary filter instead of the current Mahony filter. Despite the file name, it is not flight data. Average altitude fell by 0.57 m between the first and last minute.
