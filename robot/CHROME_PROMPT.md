# Prompt to paste into Claude in Chrome

The one job this project cannot do for itself: confirm the real MakeCode Python spelling of
every vendor call in `robot/hal.py`.

Those names were read off the extensions' TypeScript source, so the functions and their
parameters are real. What has never been observed is how MakeCode's Blocks-to-Python
converter spells them — `readUltrasonic` might surface as `read_ultrasonic`, and the program
will not run until the spelling matches. Nothing else depends on the answer: `hal.py` is the
only file in the project that names a vendor function, so a wrong guess costs one edit there
and nothing anywhere else.

Copy everything between the lines into Claude in Chrome, with a tab open and idle.

---

You are going to capture the real MakeCode Python API for a micro:bit robot project. Do not
guess or invent any function names — every name you report must be text you actually read
off the MakeCode Python editor.

**Step 1.** Navigate to https://makecode.microbit.org and create a **New Project** named
`pursuit-api-capture`. If a tour or dialog appears, dismiss it.

**Step 2.** Add two extensions **BY URL, not by searching**. Click the gear/settings icon →
**Extensions**, paste each URL below into the search box, and add the result:

- `https://github.com/DFRobot/pxt-DFRobot_MaqueenPlus_v20`
- `https://github.com/DFRobot/pxt-DFRobot_HuskyLens`

Do not search for "Maqueen Plus V3". **That search returns nothing**, and it does not mean
anything is broken: DFRobot folded V3 support into the library still published under the V2
name, so the extension you want for a V3 robot is literally called V2. Adding by URL
sidesteps the trap entirely. If a URL fails to resolve, stop and report the exact error
rather than substituting a similarly-named extension.

Report the extension name and version string each URL actually installed.

**Step 3.** Stay in the **Blocks** editor. Drag exactly one of each block below onto the
canvas, leaving every parameter at its default. If a block does not exist in the drawer,
skip it and say so — do not substitute something that looks similar.

From **Basic**: show string, show number, show icon, pause, clear screen

From **Input**: on button A pressed, button A is pressed, running time (ms)

From **Radio**: radio set group, radio send number, on radio received receivedNumber

From **Maqueen Plus (V2)**:
- I2C init
- the motor run / set motor speed block, including its direction parameter
- the motor stop block
- the line-sensor **state** block (thresholded 0/1) — note whether it takes a per-sensor
  enum, and if so list every value in that enum
- the line-sensor **raw / analog data** block, if a separate one exists
- the ultrasonic / distance-in-cm block, with its pin parameters
- the RGB / car-light colour block, and every value in its colour enum

From **HuskyLens**:
- the initialise / init I2C block
- the **init mode / algorithm** block — and list **every** value in the algorithm enum,
  especially the colour-recognition one
- the "request data once and save into result" block
- the "is a learned ID on screen" block, and every value in its result-type enum
- **every block that reads a recognised block/frame's GEOMETRY** — x centre, y centre,
  width, height, or any "read box parameter" style block. List each one and every value
  of any parameter enum it takes. These are the blocks the stop-sign distance-from-size
  calibration needs, and none of them has ever been captured — if they do not exist in
  the drawer, say so explicitly, because the code falls back to a position-armed stop.

Also from **Maqueen Plus (V2)**, specifically for the V3 hardware question:
- ANY block whose name mentions laser, ranging, TOF, or an 8×8 / matrix distance sensor.
  The V3 robot ships a matrix-laser ranger rather than the V2's ultrasonic, and whether
  the V2-named extension's ultrasonic block returns anything on a V3 has never been
  observed. List every distance-flavoured block you can find, with parameters.

**Step 4.** Switch the editor from **Blocks** to **Python** using the dropdown at the top
centre (it may read "Blocks | JavaScript | Python", or sit behind a chevron).

**Step 5.** Select the entire contents of the Python editor and report it back verbatim, in
a single code block. Every line, including any `basic.forever` / `def on_forever()` wrapper
MakeCode adds. Do not clean it up, reformat it, reorder it, or drop anything that looks like
boilerplate — the boilerplate is part of what I am checking.

**Step 6.** Report separately:
- the exact version string of each extension (Extensions dialog, or the project's `pxt.json`)
- any block from Step 3 you could not find
- the full contents of every enum you were asked to list

Do not click Download, do not attempt to pair or flash a device, and do not accept any
dialog asking to connect to hardware over WebUSB.

---

## What to do with the answer

Correct any differing spelling in `robot/hal.py`, then re-run:

    python3 robot/build.py && python3 robot/test_robot.py

The colour-recognition enum value matters most. `hal_init_camera()` assumes
`protocolAlgorithm.ALGORITHM_COLOR_RECOGNITION`, and the stop signs are the one feature that
cannot work if that name is wrong.
