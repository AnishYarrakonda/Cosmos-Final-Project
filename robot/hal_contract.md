# HAL contract

`robot/hal.py` is the only file in this project that names a vendor function. Everything
else — `rules.py`, `drive.py`, `proto.py`, the three `*_main.py` programs — talks to the
hardware exclusively through the `hal_*` functions below.

`robot/test_robot.py` enforces this: it fails the build if a `maqueenPlusV2.*`,
`huskylens.*`, `basic.*` or `input.*` call appears in any function whose name does not
start with `hal_`. That is not tidiness for its own sake. Every vendor name in this project
is a plausible guess at MakeCode's snake_case conversion of a real TypeScript function
(see `CHROME_PROMPT.md`), and when one of them turns out to be wrong, the cost of fixing it
must be one edit in one file rather than a search across 1500 generated lines.

## The functions

| Function | Returns | Contract |
|---|---|---|
| `hal_init_common()` | — | I2C + radio group. Run once, before anything else. |
| `hal_init_camera()` | — | HuskyLens into **COLOR_RECOGNITION**. One algorithm at a time. |
| `hal_motors(l, r)` | — | Percent, **-100..100**, signed. Splits sign/magnitude for the unsigned vendor API and lifts anything in the 0..`MOTOR_PWM_MIN` dead band up to the floor. |
| `hal_stop()` | — | Both motors off. |
| `hal_read_line()` | list of 5 ints | Thresholded 0/1, **leftmost first**. Five sensors, not four. |
| `hal_read_distance_cm()` | number | Ultrasonic. May read 0 or garbage with nothing in front — every caller checks `> 0` first. |
| `hal_red_in_view()` | bool | Learned red anywhere in frame. **No distance in this answer** — callers gate on the ultrasonic too. |
| `hal_set_rgb(r, g, b)` | — | Snapped to the board's fixed palette. Only primaries are ever asked for. |
| `hal_show_string/number/ok/fail()` | — | 5x5 matrix. |
| `hal_clear_display()` | — | |
| `hal_radio_send(n)` | — | One number. See `proto.py` for the packing. |
| `hal_radio_recv()` | int | Non-blocking. **-1 when empty.** Drains the inbox the receive handler fills. |
| `hal_button_a/b()` | bool | |
| `hal_millis()` | int | Milliseconds since boot. |
| `hal_pause(ms)` | — | |

## Things that will bite

**The extension for a V3 robot is called V2.** DFRobot merged V3 support into the V2
library and kept the name. Searching MakeCode for "Maqueen Plus V3" returns nothing. Add
both extensions by URL.

**Five line sensors, not four.** Getting this wrong shifts every sensor index and the line
follower steers toward the wrong side.

**Motors take 0..255 with a separate direction enum**, not a signed value. `hal_motors` is
the only place that knows this.

**There is no encoder tick count.** The nearest thing the extension offers is
`read_real_time_speed`, which is a *rate*. An earlier version of this project differenced
it and divided by a ticks-per-inch constant, which computes an acceleration and calls it a
distance. Nothing reads the encoders now; position comes from junction landmarks plus
elapsed time (see the header of `drive.py`). **Do not reintroduce an encoder dependency.**

**`is_appear()` returns a boolean with no distance.** There is no verified block-size getter
in the captured API, so "how close is that sign" is answered by the ultrasonic, not the
camera.

**Red is taught on the device, not in code.** Point the HuskyLens at the sign, press its
learn button, and it becomes id 1 (`RED_LEARNED_ID`). No line of code can do this for you.

## Uncalibrated, and load-bearing

All in `config/mat_config.json` under `robot_tuning`. Every one of these is a guess:

- `SPEED_PCT` — motor percentages → in/s. Drive 1 m of tape at each level, time it, and set
  `dynamics.V_SLOW/V_CRUISE/V_FAST` to what you measured. Lap timing depends on this.
- `LINE_TAPE_VALUE` — what `read_line_sensor_state()` returns when the sensor is **over the
  tape**. `hal_read_line()` normalises against it, so everything above the HAL reads "1
  means on the road" whichever way round the mat is printed. **The most important single
  number in the project**, and it has two plausible values. Hold B at power-on for the
  self-test. (It replaces `BLUE_RAW_LO`/`BLUE_RAW_HI`, which held this title while being
  read by nothing: junction detection has always used the thresholded bits.)
- `KP` — line-following gain.
- `UTURN_PIVOT_MS` — time to pivot 180°.
- `BANK_EXIT_MS` — time for a robber to drive off the bank building onto the line.
- `STOP_SIGN_DIST_CM` — how close counts as "at the sign".
