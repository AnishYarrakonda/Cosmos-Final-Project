# ============================================================================
# Laptop radio monitor for the two-cop test.py program.
#
# Paste this onto a plain micro:bit connected to the laptop over USB. It joins
# the same radio group as the cops and prints every valid position packet to
# the MakeCode serial console / serial terminal. No Maqueen or HuskyLens
# extensions are needed for this monitor.
# ============================================================================

RADIO_GROUP = 23

MODE_DRIVE = 1
MODE_WAIT = 2
MODE_CROSS = 3

# Serial map shaped like the real mat: two tall loops sharing the center
# vertical road, plus the complete middle horizontal road. It still displays
# the robots' BELIEVED graph positions rather than an external camera fix.
GRID_W = 31
GRID_H = 21
RENDER_MS = 800

# TOP, RIGHT, BOTTOM, LEFT, CENTER in serial-grid coordinates.
NODE_X = [15, 28, 15, 2, 15]
NODE_Y = [1, 10, 19, 10, 10]
DE_TAIL = [
    0, 1, 1, 2, 2, 3, 3, 0,
    0, 4, 4, 2, 1, 4, 4, 3
]
DE_HEAD = [
    1, 0, 2, 1, 3, 2, 0, 3,
    4, 0, 2, 4, 4, 1, 3, 4
]

up_edge = -1
up_fraction = 0
up_speed_cm_s = 0
up_mode = MODE_DRIVE
down_edge = -1
down_fraction = 0
down_speed_cm_s = 0
down_mode = MODE_DRIVE
next_render_ms = 0
grid_x = 0
grid_y = 0


def mode_name(mode: number):
    if mode == MODE_WAIT:
        return "WAIT"
    if mode == MODE_CROSS:
        return "CROSS"
    return "DRIVE"


def grid_position(directed_edge: number, fraction_percent: number):
    # Function outputs use globals because MakeCode Python has no tuples.
    global grid_x, grid_y
    edge = directed_edge
    percent = fraction_percent

    # Outer reverse edges use the same physical curve in reverse.
    if edge < 8 and edge % 2 == 1:
        edge = edge - 1
        percent = 99 - percent

    tail = DE_TAIL[edge]
    head = DE_HEAD[edge]
    fraction = percent / 99

    if edge < 8:
        # A quadratic curve accurately shows each rounded outer quadrant.
        # Controls: top-right, bottom-right, bottom-left, top-left.
        control_x = 28
        control_y = 1
        if edge == 2:
            control_x = 28
            control_y = 19
        elif edge == 4:
            control_x = 2
            control_y = 19
        elif edge == 6:
            control_x = 2
            control_y = 1
        inverse = 1 - fraction
        grid_x = Math.round(
            inverse * inverse * NODE_X[tail]
            + 2 * inverse * fraction * control_x
            + fraction * fraction * NODE_X[head])
        grid_y = Math.round(
            inverse * inverse * NODE_Y[tail]
            + 2 * inverse * fraction * control_y
            + fraction * fraction * NODE_Y[head])
    else:
        # Center spokes are straight on the real mat.
        grid_x = Math.round(
            NODE_X[tail] + (NODE_X[head] - NODE_X[tail]) * fraction)
        grid_y = Math.round(
            NODE_Y[tail] + (NODE_Y[head] - NODE_Y[tail]) * fraction)
    if grid_x < 0:
        grid_x = 0
    if grid_x >= GRID_W:
        grid_x = GRID_W - 1
    if grid_y < 0:
        grid_y = 0
    if grid_y >= GRID_H:
        grid_y = GRID_H - 1


def track_cell(x: number, y: number):
    # Exact center vertical and middle horizontal roads.
    if x == NODE_X[4] and y >= NODE_Y[0] and y <= NODE_Y[2]:
        return 1
    if y == NODE_Y[4] and x >= NODE_X[3] and x <= NODE_X[1]:
        return 1

    # Fixed raster of the four rounded outer sections. This produces the same
    # shape as the quadratic position projection without recomputing hundreds
    # of curve samples for every character in every frame.
    if y == 1 or y == 19:
        if x >= 10 and x <= 20:
            return 1
    elif y == 2 or y == 18:
        if (x >= 7 and x <= 9) or (x >= 21 and x <= 23):
            return 1
    elif y == 3 or y == 17:
        if (x >= 5 and x <= 6) or (x >= 24 and x <= 25):
            return 1
    elif y == 4:
        if (x >= 4 and x <= 5) or x == 26:
            return 1
    elif y == 16:
        if x == 4 or (x >= 25 and x <= 26):
            return 1
    elif y == 5 or y == 15:
        if (x >= 3 and x <= 4) or (x >= 26 and x <= 27):
            return 1
    elif y == 6 or y == 14:
        if x == 3 or x == 27:
            return 1
    elif y == 7:
        if (x >= 2 and x <= 3) or x == 28:
            return 1
    elif y == 13:
        if x == 2 or (x >= 27 and x <= 28):
            return 1
    elif y == 8 or y == 9 or y == 11 or y == 12:
        if x == 2 or x == 28:
            return 1
    return 0


def node_cell(x: number, y: number):
    node = 0
    while node < 5:
        if NODE_X[node] == x and NODE_Y[node] == y:
            return 1
        node = node + 1
    return 0


def on_received_number(received_number: number):
    global up_edge, up_fraction, up_speed_cm_s, up_mode
    global down_edge, down_fraction, down_speed_cm_s, down_mode
    # test.py packet format:
    # sender(1) | directed-edge(2) | fraction-percent(2) |
    # payload(4) | mode(1)
    sender = Math.floor(received_number / 1000000000) % 10
    directed_edge = Math.floor(received_number / 10000000) % 100
    fraction_percent = Math.floor(received_number / 100000) % 100
    payload = Math.floor(received_number / 10) % 10000
    mode = received_number % 10

    # Ignore unrelated traffic from another project on the same radio group.
    if sender < 0 or sender > 1:
        return
    if directed_edge < 0 or directed_edge > 15:
        return
    if fraction_percent < 0 or fraction_percent > 99:
        return
    if mode < MODE_DRIVE or mode > MODE_CROSS:
        return

    speed_cm_s = 0
    if mode == MODE_WAIT:
        speed_cm_s = 0
    else:
        confidence = Math.floor(payload / 1000) * 10
        speed_cm_s = (payload % 1000) / 10
    if sender == 0:
        up_edge = directed_edge
        up_fraction = fraction_percent
        up_speed_cm_s = speed_cm_s
        up_mode = mode
    else:
        down_edge = directed_edge
        down_fraction = fraction_percent
        down_speed_cm_s = speed_cm_s
        down_mode = mode


def render_grid():
    global next_render_ms

    now_ms = input.running_time()
    if now_ms < next_render_ms:
        return
    next_render_ms = now_ms + RENDER_MS

    # Do not print a misleading empty map before the first radio fix.
    if up_edge < 0 and down_edge < 0:
        serial.write_line("waiting for U/D radio positions...")
        return

    up_x = -1
    up_y = -1
    down_x = -1
    down_y = -1
    if up_edge >= 0:
        grid_position(up_edge, up_fraction)
        up_x = grid_x
        up_y = grid_y
    if down_edge >= 0:
        grid_position(down_edge, down_fraction)
        down_x = grid_x
        down_y = grid_y

    serial.write_line(
        "t=" + str(now_ms)
        + "  U(edge=" + str(up_edge)
        + ", progress=" + str(up_fraction) + "%"
        + ", v=" + str(up_speed_cm_s)
        + ", " + mode_name(up_mode) + ")"
        + "  D(edge=" + str(down_edge)
        + ", progress=" + str(down_fraction) + "%"
        + ", v=" + str(down_speed_cm_s)
        + ", " + mode_name(down_mode) + ")")

    serial.write_line("+-------------------------------+")
    y = 0
    while y < GRID_H:
        row = "|"
        x = 0
        while x < GRID_W:
            if x == up_x and y == up_y:
                row = row + "U"
            elif x == down_x and y == down_y:
                row = row + "D"
            elif node_cell(x, y) == 1:
                row = row + "+"
            elif track_cell(x, y) == 1:
                row = row + "."
            else:
                # Dashes survive MakeCode's HTML serial-console whitespace
                # collapsing, so every row keeps its exact width and shape.
                row = row + "-"
            x = x + 1
        row = row + "|"
        serial.write_line(row)
        y = y + 1
    serial.write_line("+-------------------------------+")
    serial.write_line("")


radio.on_received_number(on_received_number)
radio.set_group(RADIO_GROUP)
basic.show_string("LOG")
serial.write_line("test_home ready; radio group=" + str(RADIO_GROUP))
basic.forever(render_grid)
