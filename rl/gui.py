"""Live desktop viewer for the measured Pursuit City RL environment.

Run from the repository root:

    python -m rl.gui

The GUI uses only the Python standard library (Tkinter).  The default driver is
the environment's deterministic scripted baseline; replace the call to
``env.scripted_actions()`` in ``tick`` with a model prediction to watch a
learned policy in exactly the same viewer.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from typing import Dict, List, Tuple

from rl.env import (
    AGENT_IDS,
    AGENT_NAMES,
    COPS,
    PHASE_DONE,
    PHASE_NAMES,
    ROBBERS,
    PursuitCityRLEnv,
)


TEAM_COLORS = {
    0: "#36a7ff",
    1: "#7dd3fc",
    2: "#ff5252",
    3: "#ff9b71",
}

MAT_HALF_WIDTH_CM = 52.0
MAT_HALF_HEIGHT_CM = 57.0
MAT_WHITE = "#f4f1e8"
MAT_NAVY = "#39475d"
MAT_YELLOW = "#f4bd24"
MAT_GRID_BLUE = "#4d78a9"
TRACK_WHITE = "#f4f3e9"


class PursuitCityGUI:
    def __init__(self, seed: int = 0):
        import tkinter as tk
        from tkinter import ttk

        self.tk = tk
        self.ttk = ttk
        self.root = tk.Tk()
        self.root.title("Pursuit City — measured RL environment")
        self.root.geometry("1280x820")
        self.root.minsize(1050, 700)
        self.root.configure(bg="#091426")

        self.seed_var = tk.StringVar(value=str(seed))
        self.speed_var = tk.DoubleVar(value=1.0)
        self.paused = False
        self.last_wall = time.perf_counter()
        self.accumulator = 0.0
        self.env = PursuitCityRLEnv(seed=seed)

        self._build_controls()
        self._build_canvas()
        self._build_sidebar()
        self._redraw()
        self.root.after(16, self.tick)

    def _build_controls(self) -> None:
        tk = self.tk
        ttk = self.ttk
        bar = tk.Frame(self.root, bg="#101f35", padx=12, pady=8)
        bar.pack(side=tk.TOP, fill=tk.X)

        tk.Label(
            bar,
            text="PURSUIT CITY",
            fg="#f5f8ff",
            bg="#101f35",
            font=("Segoe UI Semibold", 16),
        ).pack(side=tk.LEFT, padx=(0, 20))
        tk.Label(bar, text="Seed", fg="#9fb1c9", bg="#101f35").pack(side=tk.LEFT)
        tk.Entry(
            bar,
            textvariable=self.seed_var,
            width=7,
            bg="#172a45",
            fg="white",
            insertbackground="white",
            relief=tk.FLAT,
        ).pack(side=tk.LEFT, padx=(6, 12), ipady=4)
        ttk.Button(bar, text="Reset", command=self.reset).pack(side=tk.LEFT, padx=4)
        self.pause_button = ttk.Button(bar, text="Pause", command=self.toggle_pause)
        self.pause_button.pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="Start pursuit", command=self.force_pursuit).pack(
            side=tk.LEFT, padx=4
        )

        tk.Label(bar, text="Playback", fg="#9fb1c9", bg="#101f35").pack(
            side=tk.LEFT, padx=(24, 6)
        )
        tk.Scale(
            bar,
            from_=0.25,
            to=8.0,
            resolution=0.25,
            orient=tk.HORIZONTAL,
            variable=self.speed_var,
            length=190,
            showvalue=True,
            bg="#101f35",
            fg="white",
            troughcolor="#263b59",
            highlightthickness=0,
        ).pack(side=tk.LEFT)
        tk.Label(
            bar,
            text="scripted baseline · actions update at 5 Hz",
            fg="#7186a2",
            bg="#101f35",
            font=("Segoe UI", 9),
        ).pack(side=tk.RIGHT)

    def _build_canvas(self) -> None:
        tk = self.tk
        body = tk.Frame(self.root, bg="#091426")
        body.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(
            body,
            bg="#07182f",
            highlightthickness=0,
            width=930,
            height=740,
        )
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=(10, 4), pady=10)
        self.canvas.bind("<Configure>", lambda _event: self._redraw())

    def _build_sidebar(self) -> None:
        tk = self.tk
        panel = tk.Frame(self.root, width=310, bg="#101f35", padx=14, pady=12)
        panel.pack(side=tk.RIGHT, fill=tk.Y, padx=(4, 10), pady=10)
        panel.pack_propagate(False)

        self.phase_label = tk.Label(
            panel,
            text="",
            anchor="w",
            justify=tk.LEFT,
            bg="#101f35",
            fg="white",
            font=("Segoe UI Semibold", 18),
        )
        self.phase_label.pack(fill=tk.X)
        self.clock_label = tk.Label(
            panel,
            text="",
            anchor="w",
            bg="#101f35",
            fg="#91a7c2",
            font=("Consolas", 11),
        )
        self.clock_label.pack(fill=tk.X, pady=(2, 12))

        self.robot_labels: Dict[int, object] = {}
        for robot_id in AGENT_IDS:
            label = tk.Label(
                panel,
                text="",
                anchor="w",
                justify=tk.LEFT,
                bg="#172a45",
                fg=TEAM_COLORS[robot_id],
                padx=10,
                pady=8,
                font=("Consolas", 10),
            )
            label.pack(fill=tk.X, pady=4)
            self.robot_labels[robot_id] = label

        tk.Label(
            panel,
            text="EVENTS",
            anchor="w",
            bg="#101f35",
            fg="#8ba0bb",
            font=("Segoe UI Semibold", 10),
        ).pack(fill=tk.X, pady=(16, 5))
        self.events = tk.Text(
            panel,
            height=12,
            bg="#091426",
            fg="#b9c7d8",
            relief=tk.FLAT,
            font=("Consolas", 9),
            wrap=tk.WORD,
            state=tk.DISABLED,
        )
        self.events.pack(fill=tk.BOTH, expand=True)

    def reset(self) -> None:
        try:
            seed = int(self.seed_var.get())
        except ValueError:
            seed = 0
            self.seed_var.set("0")
        self.env.reset(seed=seed)
        self.paused = False
        self.pause_button.configure(text="Pause")
        self.accumulator = 0.0
        self.last_wall = time.perf_counter()
        self._redraw()

    def toggle_pause(self) -> None:
        self.paused = not self.paused
        self.pause_button.configure(text="Resume" if self.paused else "Pause")
        self.last_wall = time.perf_counter()

    def force_pursuit(self) -> None:
        self.env.force_pursuit()
        self._redraw()

    def tick(self) -> None:
        now = time.perf_counter()
        elapsed = min(0.25, now - self.last_wall)
        self.last_wall = now
        if not self.paused and self.env.phase != PHASE_DONE:
            self.accumulator += elapsed * self.speed_var.get()
            steps = 0
            while self.accumulator >= self.env.tau and steps < 30:
                self.env.step(self.env.scripted_actions())
                self.accumulator -= self.env.tau
                steps += 1
            if steps:
                self._redraw()
        self.root.after(16, self.tick)

    def _screen(self, x: float, y: float) -> Tuple[float, float]:
        width = max(500, self.canvas.winfo_width())
        height = max(500, self.canvas.winfo_height())
        scale = self._scale()
        return width * 0.5 + x * scale, height * 0.5 - y * scale

    def _scale(self) -> float:
        width = max(500, self.canvas.winfo_width())
        height = max(500, self.canvas.winfo_height())
        return min(
            (width - 36) / (2.0 * MAT_HALF_WIDTH_CM),
            (height - 36) / (2.0 * MAT_HALF_HEIGHT_CM),
        )

    def _road_points(self, edge: int, samples: int = 100) -> List[float]:
        points: List[float] = []
        for i in range(samples + 1):
            x, y, _ = self.env.track_pose(edge * 2, i / samples)
            sx, sy = self._screen(x, y)
            points.extend((sx, sy))
        return points

    def _redraw(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        self._draw_city()
        self._draw_stop_lines()
        self._draw_robots()
        self._update_sidebar()

    def _rounded_rect(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        radius_cm: float,
        fill: str,
    ) -> None:
        first = self._screen(x0, y0)
        second = self._screen(x1, y1)
        left = min(first[0], second[0])
        right = max(first[0], second[0])
        top = min(first[1], second[1])
        bottom = max(first[1], second[1])
        radius = min(
            radius_cm * self._scale(),
            (right - left) / 2.0,
            (bottom - top) / 2.0,
        )
        self.canvas.create_rectangle(
            left + radius, top, right - radius, bottom,
            fill=fill, outline=fill,
        )
        self.canvas.create_rectangle(
            left, top + radius, right, bottom - radius,
            fill=fill, outline=fill,
        )
        for cx, cy in (
            (left + radius, top + radius),
            (right - radius, top + radius),
            (left + radius, bottom - radius),
            (right - radius, bottom - radius),
        ):
            self.canvas.create_oval(
                cx - radius,
                cy - radius,
                cx + radius,
                cy + radius,
                fill=fill,
                outline=fill,
            )

    def _draw_city(self) -> None:
        canvas = self.canvas

        # White vinyl sheet, navy road field, and yellow perimeter from the
        # supplied mat photograph.
        sheet_a = self._screen(-MAT_HALF_WIDTH_CM, MAT_HALF_HEIGHT_CM)
        sheet_b = self._screen(MAT_HALF_WIDTH_CM, -MAT_HALF_HEIGHT_CM)
        canvas.create_rectangle(
            *sheet_a, *sheet_b, fill=MAT_WHITE, outline="#d9d5ca", width=2
        )
        self._rounded_rect(-49.0, 54.0, 49.0, -54.0, 12.0, MAT_YELLOW)
        self._rounded_rect(-45.5, 50.5, 45.5, -50.5, 9.0, MAT_NAVY)

        # Thin blue reference grid printed underneath the buildings and road.
        grid_width = max(2, round(self._scale() * 0.8))
        for x in (-22.0, -10.0, 10.0, 22.0):
            top = self._screen(x, 50.0)
            bottom = self._screen(x, -50.0)
            canvas.create_line(
                *top, *bottom, fill=MAT_GRID_BLUE, width=grid_width
            )
        for y in (-24.0, -8.0, 8.0, 24.0):
            left = self._screen(-45.0, y)
            right = self._screen(45.0, y)
            canvas.create_line(
                *left, *right, fill=MAT_GRID_BLUE, width=grid_width
            )

        # Four measured 12 x 27 cm yellow building islands. The 6.5 x 21.5
        # cm white centers give the same 2.75 cm inset on every side.
        bx = self.env.building_center_x_cm
        by = (
            self.env.building_north_y_cm
            + self.env.building_south_y_cm
        ) / 2.0
        half_bw = self.env.building_outer_width_cm / 2.0
        half_bl = self.env.building_outer_length_cm / 2.0
        for x0, y0, x1, y1, label in (
            (-bx - half_bw, by - half_bl,
             -bx + half_bw, by + half_bl, "ENGINEERING"),
            (bx - half_bw, by - half_bl,
             bx + half_bw, by + half_bl, "BUILDING"),
            (-bx - half_bw, -by - half_bl,
             -bx + half_bw, -by + half_bl, "BUILDING"),
            (bx - half_bw, -by - half_bl,
             bx + half_bw, -by + half_bl, "BANK"),
        ):
            self._rounded_rect(x0, y0, x1, y1, 2.2, MAT_YELLOW)
            inset = (
                self.env.building_outer_width_cm
                - self.env.building_inner_width_cm
            ) / 2.0
            self._rounded_rect(
                x0 + inset,
                y0 + inset,
                x1 - inset,
                y1 - inset,
                0.8,
                MAT_WHITE,
            )
            cx, cy = self._screen((x0 + x1) / 2.0, (y0 + y1) / 2.0)
            canvas.create_text(
                cx,
                cy,
                text=label,
                fill="#8c8b84",
                font=("Segoe UI Semibold", 8),
            )

        track_width = max(
            4, round(self._scale() * self.env.track_line_width_cm)
        )
        for edge in range(len(self.env.edge_lengths_cm)):
            points = self._road_points(edge)
            canvas.create_line(
                *points,
                fill=TRACK_WHITE,
                width=track_width,
                smooth=False,
                capstyle=self.tk.ROUND,
                joinstyle=self.tk.ROUND,
            )

        canvas.create_text(
            20,
            20,
            anchor="nw",
            text=(
                "Origin C=(0,0) | spokes 35 / 30.5 cm | "
                "outer quadrant 35 + 12 + 2(5pi) = 78.42 cm"
            ),
            fill="#1f2a38",
            font=("Consolas", 10),
        )

    def _draw_stop_lines(self) -> None:
        # N>C and S>C are the two signed approaches.
        for de in (8, 11):
            length = self.env.edge_length(de)
            fraction = (length - self.env.stop_line_cm) / length
            x, y, heading = self.env.track_pose(de, fraction)
            sx, sy = self._screen(x, y)
            angle = math.radians(heading + 90)
            half_line = self._scale() * 2.3
            dx = math.cos(angle) * half_line
            dy = -math.sin(angle) * half_line
            self.canvas.create_line(
                sx - dx,
                sy - dy,
                sx + dx,
                sy + dy,
                fill="#ff4d5e",
                width=max(3, round(self._scale() * 0.45)),
            )

            side = 1.0 if de == 8 else -1.0
            sign_x = sx + side * self._scale() * 4.4
            sign_y = sy
            radius = self._scale() * 1.6
            sign_points: List[float] = []
            for index in range(8):
                theta = math.radians(22.5 + index * 45.0)
                sign_points.extend(
                    (
                        sign_x + math.cos(theta) * radius,
                        sign_y + math.sin(theta) * radius,
                    )
                )
            self.canvas.create_polygon(
                *sign_points,
                fill="#d52f35",
                outline=MAT_WHITE,
                width=2,
            )
            self.canvas.create_text(
                sign_x,
                sign_y,
                text="STOP",
                fill="white",
                font=("Segoe UI Semibold", 6),
            )

    def _draw_robots(self) -> None:
        scale = self._scale()
        length = max(16.0, self.env.robot_length_cm * scale)
        width = max(12.0, self.env.robot_width_cm * scale)
        for robot in self.env.robots:
            track_x, track_y, track_heading = self.env.robot_pose(robot)
            x, y, heading = track_x, track_y, track_heading
            if not robot.on_track:
                # Park in the photographed lower-right bank, facing down
                # toward its measured pickup point on the bottom white road.
                slot = robot.robot_id - ROBBERS[0]
                bank_x, bank_y = self.env.bank_start_xy_cm[slot]
                bank_heading = self.env.bank_heading_deg
                release_fraction = 0.0
                if robot.released and robot.maneuver_total_s > 0.0:
                    release_fraction = 1.0 - (
                        robot.maneuver_remaining_s / robot.maneuver_total_s
                    )
                    release_fraction = min(
                        1.0, max(0.0, release_fraction)
                    )
                x = bank_x + (track_x - bank_x) * release_fraction
                y = bank_y + (track_y - bank_y) * release_fraction
                heading = (
                    bank_heading
                    + (track_heading - bank_heading) * release_fraction
                )
            sx, sy = self._screen(x, y)
            rad = math.radians(-heading)
            forward = (math.cos(rad), math.sin(rad))
            side = (-forward[1], forward[0])
            points = []
            for along, across in (
                (length * 0.55, 0.0),
                (-length * 0.45, width * 0.5),
                (-length * 0.45, -width * 0.5),
            ):
                points.extend(
                    (
                        sx + forward[0] * along + side[0] * across,
                        sy + forward[1] * along + side[1] * across,
                    )
                )
            color = TEAM_COLORS[robot.robot_id] if robot.active else "#5e6878"
            self.canvas.create_polygon(
                *points,
                fill=color,
                outline="#ffffff",
                width=2,
            )
            self.canvas.create_text(
                sx,
                sy - width,
                text=("C%d" % (robot.robot_id + 1))
                if robot.robot_id in COPS
                else ("R%d" % (robot.robot_id - 1)),
                fill="#ffffff",
                font=("Segoe UI Semibold", 9),
            )
            if robot.capture_hold_s > 0.0:
                radius = 18 + 6 * robot.capture_hold_s / self.env.capture_hold_s
                self.canvas.create_oval(
                    sx - radius,
                    sy - radius,
                    sx + radius,
                    sy + radius,
                    outline="#ffd166",
                    width=3,
                )

    def _update_sidebar(self) -> None:
        phase = PHASE_NAMES[self.env.phase]
        phase_color = {
            "PATROL": "#70d6a4",
            "PURSUIT": "#ffca5c",
            "DONE": "#b8c1ce",
        }[phase]
        self.phase_label.configure(text=phase, fg=phase_color)
        next_text = ""
        if phase == "PATROL":
            next_text = " · alarm in %.1fs" % max(0.0, self.env.press_at_s - self.env.time_s)
        self.clock_label.configure(
            text="%6.1f s%s\nobs %d · actions %d"
            % (
                self.env.time_s,
                next_text,
                self.env.observation_size,
                self.env.n_actions,
            )
        )
        for robot in self.env.robots:
            fraction = self.env.fraction(robot)
            x, y, heading = self.env.robot_pose(robot)
            state = (
                "captured"
                if not robot.active
                else "bank"
                if not robot.on_track
                else "turning"
                if robot.maneuver != 0
                else "driving"
            )
            self.robot_labels[robot.robot_id].configure(
                text=(
                    "%-8s  %-8s\n"
                    "%-4s  %5.1f cm/s  %5.1f%%\n"
                    "xy %+5.1f,%+5.1f cm  h %3.0f\n"
                    "action %-15s"
                )
                % (
                    AGENT_NAMES[robot.robot_id],
                    state,
                    self._road_name(robot.de),
                    robot.speed_cm_s,
                    fraction * 100.0,
                    x,
                    y,
                    heading,
                    self._action_name(robot.last_action),
                )
            )

        lines = self.env.event_log[-12:]
        self.events.configure(state=self.tk.NORMAL)
        self.events.delete("1.0", self.tk.END)
        self.events.insert("1.0", "\n".join(lines))
        self.events.configure(state=self.tk.DISABLED)
        self.events.see(self.tk.END)

    @staticmethod
    def _road_name(de: int) -> str:
        from rl.env import de_name

        return de_name(de)

    @staticmethod
    def _action_name(action: int) -> str:
        from rl.env import action_name

        return action_name(action)

    def run(self) -> None:
        self.root.mainloop()


def headless(seed: int, steps: int) -> dict:
    env = PursuitCityRLEnv(seed=seed)
    for _ in range(steps):
        _, _, terminated, truncated, _ = env.step(env.scripted_actions())
        if terminated or truncated:
            break
    return env.summary()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--headless",
        action="store_true",
        help="run without opening a window (useful for verification)",
    )
    parser.add_argument("--steps", type=int, default=900)
    args = parser.parse_args()
    if args.headless:
        print(json.dumps(headless(args.seed, args.steps), indent=2))
        return 0
    PursuitCityGUI(seed=args.seed).run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
