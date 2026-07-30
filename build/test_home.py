# ============================================================================
# Two-cop pause remote for build/test.py.
#
# Paste this onto the plain micro:bit connected to the laptop:
#   A: pause/resume the UP robot only.
#   B: pause/resume the DN robot only.
#
# An illuminated left dot means UP is paused.
# An illuminated right dot means DN is paused.
# No serial logging, Maqueen extension, or HuskyLens extension is required.
# ============================================================================

RADIO_GROUP = 23
REMOTE_PAUSE_UP = 2000000101
REMOTE_RESUME_UP = 2000000102
REMOTE_PAUSE_DN = 2000000111
REMOTE_RESUME_DN = 2000000112
COMMAND_REPEATS = 4
COMMAND_REPEAT_MS = 30

up_paused = 0
down_paused = 0


def draw_status():
    basic.clear_screen()
    if up_paused == 1:
        led.plot(1, 2)
    if down_paused == 1:
        led.plot(3, 2)


def send_repeated(command: number):
    count = 0
    while count < COMMAND_REPEATS:
        radio.send_number(command)
        basic.pause(COMMAND_REPEAT_MS)
        count = count + 1


def on_button_pressed_a():
    global up_paused
    if up_paused == 0:
        up_paused = 1
        send_repeated(REMOTE_PAUSE_UP)
    else:
        up_paused = 0
        send_repeated(REMOTE_RESUME_UP)
    draw_status()


def on_button_pressed_b():
    global down_paused
    if down_paused == 0:
        down_paused = 1
        send_repeated(REMOTE_PAUSE_DN)
    else:
        down_paused = 0
        send_repeated(REMOTE_RESUME_DN)
    draw_status()


radio.set_group(RADIO_GROUP)
radio.set_transmit_power(7)
input.on_button_pressed(Button.A, on_button_pressed_a)
input.on_button_pressed(Button.B, on_button_pressed_b)
draw_status()
