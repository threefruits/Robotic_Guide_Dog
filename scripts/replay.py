"""Plot recorded guide-dog simulations in world coordinates."""

import argparse
import csv
import json
from pathlib import Path
from time import monotonic
from typing import NamedTuple

import numpy as np
from matplotlib import pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Arc, Circle, Rectangle
from matplotlib.transforms import Affine2D

TITLES = {
    "junction": "Tight turn",
    "local": "Local obstacles",
    "corridor": "Global + local",
    "comfort": "Comfort planning",
    "door": "Door passage",
}
LAYERS = {"l": "lidar", "p": "prediction", "r": "route", "d": "disks"}


def directories(root, scene=None):
    """Accept a run root, a group, or an individual scene directory."""
    found = []
    for name in TITLES:
        if scene and scene != name:
            continue
        group = "experiments" if name in ("comfort", "door") else "geometric"
        for folder in (root / group / name, root / name, root):
            if folder.name == name and (folder / "scene.json").is_file():
                found.append(folder)
                break
    if not found:
        raise SystemExit(f"No matching simulation in {root}. Run 'pixi run demo' first.")
    return found


def index(times, t):
    """The most recent sample at or before t, including the switch instant."""
    return max(0, times.searchsorted(t, side="right") - 1)


def xy(table, prefix):
    return np.column_stack((table[prefix + "x_m"], table[prefix + "y_m"]))


class Sample(NamedTuple):
    index: int
    robot: np.ndarray
    human: np.ndarray
    yaw: float
    reading: float


class Run:
    def __init__(self, folder):
        self.folder = folder
        self.name = folder.name
        self.scene = json.loads((folder / "scene.json").read_text())
        self.door = self.name == "door"
        self.hybrid = "leash_m" in self.scene
        with (folder / "events.csv").open() as stream:
            events = list(csv.DictReader(stream))
        self.switches = np.array([float(e["time_s"]) for e in events])
        self.modes = [e["mode"] for e in events]
        if not events:
            self.switches, self.modes = np.array([0.0]), ["Stopped"]

        def table(name):
            return np.genfromtxt(folder / name, delimiter=",", names=True, ndmin=1)

        f = self.frames = table("trajectory.csv")
        self.times = f["time_s"]
        self.duration = self.times[-1]
        prefix = "" if self.hybrid else "robot_"
        self.robot, self.human = xy(f, prefix), xy(f, "human_")
        self.yaw = np.unwrap(f["theta_rad" if self.hybrid else "yaw_rad"])
        self.route = (
            xy(table("waypoints.csv"), "") if (folder / "waypoints.csv").exists() else np.empty((0, 2))
        )
        self.scans = np.loadtxt(folder / "lidar.csv", delimiter=",", skiprows=1, ndmin=2)
        plans = table("plans.csv")
        starts = np.flatnonzero(plans["node"] == 0)
        self.plan_times = plans["start_s"][starts]
        self.paths = np.split(xy(plans, prefix), starts[1:])
        self.predicted_human = (
            np.split(xy(plans, "human_"), starts[1:]) if self.name == "comfort" else None
        )
        if self.hybrid:
            # A control is held until the next decision, including across sensor samples.
            self.signal_t = np.r_[self.plan_times, self.duration]
            forces = plans["force_N"][starts]
            self.signal = np.r_[forces, forces[-1] if len(forces) else 0.0]
        else:
            self.signal_t = self.times
            self.signal = np.degrees(f["door_angle_rad"]) if self.door else f["force_N"]

    def mode(self, t):
        return self.modes[index(self.switches, t)]

    def interval(self, mode):
        for start, end, label in zip(self.switches, self.switches[1:], self.modes):
            if label == mode and start > 0:
                return start, end
        return None

    def sample(self, t):
        i = index(self.times, t)
        j = min(i + 1, len(self.times) - 1)
        dt = self.times[j] - self.times[i]
        u = (t - self.times[i]) / dt if dt > 0 else 0

        # Interpolating the two endpoints directly keeps the person fixed while slack.
        def lerp(v):
            return v[i] + u * (v[j] - v[i])

        reading = self.signal[index(self.signal_t, t)] if self.hybrid else lerp(self.signal)
        return Sample(i, lerp(self.robot), lerp(self.human), lerp(self.yaw), reading)


def default_layers(name):
    return set(
        {"corridor": ["lidar", "route"], "comfort": ["route"], "door": ["prediction"]}.get(name, [])
    )


def draw_map(ax, run, t, layers):
    ax.clear()
    scene = run.scene
    ax.set(xlim=(0, scene["width_m"]), ylim=(0, scene["height_m"]), xticks=[], yticks=[], aspect="equal")
    i, robot, human, yaw, reading = run.sample(t)
    frame, mode = run.frames[i], run.mode(t)
    forward = np.array([np.cos(yaw), np.sin(yaw)])
    attachment = robot - scene.get("rear_m", 0) * forward

    if "lidar" in layers and len(run.scans):
        scan = run.scans[index(run.scans[:, 0], t)]
        ranges = scan[4:]
        angles = scan[3] + np.arange(len(ranges)) * (2 * np.pi / len(ranges))
        ends = scan[1:3] + ranges[:, None] * np.column_stack((np.cos(angles), np.sin(angles)))
        rays = np.stack((np.broadcast_to(scan[1:3], ends[::10].shape), ends[::10]), axis=1)
        ax.add_collection(LineCollection(rays, colors="0.84", linewidths=0.7))
        hits = ends[ranges < scene["lidar_range_m"] - 0.001]
        ax.plot(*hits.T, ".", ms=3, color="0.45", zorder=1)

    for item in scene["obstacles"]:
        center = np.array(item["center_m"])
        if "radius_m" in item:
            ax.add_patch(Circle(center, item["radius_m"], color="0.15"))
        else:
            half = np.array(item["half_size_m"])
            ax.add_patch(Rectangle(center - half, *(2 * half), color="0.15", lw=2))
    if "route" in layers:
        route = run.route
        if run.door:
            route = route[:3] if mode in ("Navigate to door", "Open door") else route[3:]
        ax.plot(*route.T, "--", color="0.55")

    if mode != "Open door":
        first = index(run.times, run.switches[2]) if run.door and mode in ("Enter room", "Inside") else 0
        ax.plot(*np.vstack((run.robot[first : i + 1], robot)).T, color="0.1", lw=2.5)
        ax.plot(*np.vstack((run.human[first : i + 1], human)).T, ":", color="0.25", lw=2.5)
    if "prediction" in layers and mode not in ("Open door", "Inside") and len(run.plan_times):
        k = index(run.plan_times, t)
        ax.plot(*run.paths[k].T, "o-", color="0.25", mfc="white")
        if run.predicted_human:
            ax.plot(*run.predicted_human[k].T, "--", color="0.25")
    ax.plot(*scene["goal_m"], "kx", ms=14, mew=2.5)

    label = mode
    if run.door:
        hinge, length = np.array(scene["hinge_m"]), scene["panel_m"]
        angle = np.radians(reading)
        tip = hinge + length * np.array([-np.sin(angle), np.cos(angle)])
        ax.add_patch(Arc(hinge, 2 * length, 2 * length, theta1=90, theta2=180, color="0.6", ls=":"))
        ax.plot(*np.stack((hinge, tip)).T, "ko-", lw=5, mfc="white")
        if frame["door_handle_held"]:
            ax.plot(*np.stack((human, tip)).T, "k-", lw=2.5)
            label = "Pulling the door" if reading < 89.99 else "Door open"
        elif mode == "Open door":
            if frame["guide_held"]:
                label = "Guide held" if reading else "At the door"
            else:
                label = "Returning to guide" if reading else "Guide released"

    if mode == "Slack":
        delta = attachment - human
        gap = np.linalg.norm(delta)
        bend = 0.84 * np.sqrt(max(0, scene["leash_m"] ** 2 - gap**2))
        normal = np.array([-delta[1], delta[0]]) / max(gap, 1e-9)
        u = np.linspace(0, 1, 40)[:, None]
        curve = human + u * delta + 2 * u * (1 - u) * bend * normal
        ax.plot(*curve.T, "k--", lw=2.5)
    elif run.door and not frame["guide_held"]:
        tip = [frame["guide_tip_x_m"], frame["guide_tip_y_m"]]
        ax.plot(*np.stack((attachment, tip)).T, "k-o", mfc="white", lw=2.5)
    else:
        ax.plot(*np.stack((attachment, human)).T, "k-", lw=2.5)

    if "disks" in layers:
        offset = scene.get("disk_offset_m", 0)
        for dx in [-offset, offset] if offset else [0]:
            ax.add_patch(Circle(robot + dx * forward, scene["robot_radius_m"], fill=False, ec="0.45"))
        ax.add_patch(Circle(human, scene["human_radius_m"], fill=False, ec="0.45"))
    ax.add_patch(Circle(human, 0.78 * scene["human_radius_m"], fc="white", ec="black", lw=2.5, zorder=3))
    ax.plot(*human, "ko", ms=4, zorder=4)
    size = 0.56 if run.name == "comfort" else 0.42
    transform = Affine2D().rotate(yaw).translate(*robot) + ax.transData
    ax.add_patch(Rectangle((-size / 2, -0.1425), size, 0.285, fc="black", transform=transform, zorder=3))
    ax.plot(
        size * np.array([-0.28, 0.28, 0.08, 0.28, 0.08]),
        [0, 0, 0.06, 0, -0.06],
        color="white",
        lw=1.7,
        transform=transform,
        zorder=4,
    )
    if run.door:
        value = f"Door {reading:.0f}°"
        if mode == "Open door":
            value = f"Parked {np.degrees(yaw):.0f}°    {value}"
    else:
        value = f"{np.interp(t, run.times, run.frames['length_m']):.2f} m    {reading:.1f} N"
    return label, value


class View:
    def __init__(self, fig, run):
        self.run, self.fig = run, fig
        self.layers = default_layers(run.name)
        fig.clear()
        self.ax = fig.add_axes([0.055, 0.265, 0.89, 0.625])
        fig.text(0.06, 0.94, TITLES[run.name], size=21, weight="bold", va="center")
        self.label = fig.text(0.5, 0.94, "", size=20, weight="bold", ha="center", va="center")
        self.reading = fig.text(0.94, 0.94, "", size=17, ha="right", va="center")
        fig.text(0.5, 0.22, "▬   Robot      ··· ○   Person      ×   Goal", size=15, ha="center")
        ax = self.history = fig.add_axes([0.085, 0.098, 0.855, 0.092])
        high = 90 if run.door else (85 if run.hybrid else 24)
        unit = "°" if run.door else " N"
        ax.set(
            xlim=(0, run.duration),
            ylim=(-0.27 * high, high * 1.05),
            xticks=[],
            yticks=[0, high],
            yticklabels=["0", f"{high}{unit}"],
        )
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, labelsize=13)
        if not run.door:
            ax.axhline(run.scene["threshold_N"], color="0.6", ls="--", lw=1)
        ax.plot(
            run.signal_t,
            run.signal,
            color="black",
            lw=1.8,
            drawstyle="steps-post" if run.hybrid else "default",
        )
        for start, end, mode in zip(run.switches, [*run.switches[1:], run.duration], run.modes):
            ax.axvline(start, ls=":", color="0.55", lw=1)
            active = mode in ("Taut", "Walk", "Navigate to door", "Enter room")
            ax.axvspan(start, end, ymin=0, ymax=0.17, ec="black", fc="black" if active else "white")
            if end - start > run.duration * 0.065:
                ax.text((start + end) / 2, -0.35 * high, mode, ha="center", va="top", fontsize=13)
        self.cursor = ax.axvline(0, color="black", lw=2.5)

    def seek(self, t):
        self.t = float(np.clip(t, 0, self.run.duration))
        label, value = draw_map(self.ax, self.run, self.t, self.layers)
        self.label.set_text(label)
        self.reading.set_text(f"{value}      {self.t:.2f} s")
        self.cursor.set_xdata([self.t, self.t])

    def jump(self, forward):
        switches = self.run.switches
        targets = switches[switches > self.t + 1e-6] if forward else switches[switches < self.t - 1e-6]
        self.seek(
            targets[0 if forward else -1] if len(targets) else (self.run.duration if forward else 0)
        )


class Player:
    """Desktop controls for the same figures used by the media exporter."""

    def __init__(self, folders):
        self.folders, self.speed = folders, 1.0
        self.fig = plt.figure(figsize=(15, 9), dpi=75)
        canvas = self.fig.canvas
        canvas.manager.set_window_title("Guide dog planning")
        canvas.mpl_disconnect(canvas.manager.key_press_handler_id)
        canvas.mpl_connect("key_press_event", lambda event: self.key(event.key))
        canvas.mpl_connect("button_press_event", self.click)
        self.timer = canvas.new_timer(interval=33)
        self.timer.add_callback(self.tick)
        self.select(0)

    def select(self, i):
        self.position = i % len(self.folders)
        self.view = View(self.fig, Run(self.folders[self.position]))
        self.status = self.fig.text(0.5, 0.012, "", ha="center", fontsize=12)
        self.pause(0)

    def draw(self):
        action = "Pause" if self.playing else "Play"
        self.status.set_text(
            f"Space  {action}     ← →  Switch     ↑ ↓  {self.speed:g}×     Tab  Scene"
            "     L  LiDAR     P  Prediction     R  Route     D  Disks"
        )
        self.fig.canvas.draw_idle()

    def pause(self, t):
        self.playing = False
        self.timer.stop()
        self.view.seek(t)
        self.draw()

    def tick(self):
        now = monotonic()
        t = self.view.t + self.speed * (now - self.last)
        self.last = now
        if t >= self.view.run.duration:
            self.pause(self.view.run.duration)
        else:
            self.view.seek(t)
            self.draw()

    def click(self, event):
        if event.inaxes is self.view.history and event.xdata is not None:
            self.pause(event.xdata)

    def key(self, key):
        if key == " ":
            if self.playing:
                return self.pause(self.view.t)
            if self.view.t == self.view.run.duration:
                self.view.seek(0)
            self.last = monotonic()
            self.playing = True
            self.timer.start()
        elif key in ("left", "right"):
            self.timer.stop()
            self.playing = False
            self.view.jump(key == "right")
        elif key in ("up", "down"):
            self.speed = np.clip(self.speed * (2 if key == "up" else 0.5), 0.25, 4)
        elif key in LAYERS:
            self.view.layers ^= {LAYERS[key]}
            self.view.seek(self.view.t)
        elif key == "home":
            return self.pause(0)
        elif key == "tab":
            return self.select(self.position + 1)
        elif key in ("q", "escape"):
            return plt.close(self.fig)
        self.draw()


def run_parser(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("root", type=Path, nargs="?", default=Path("output"))
    parser.add_argument("--scene", choices=TITLES)
    return parser


def main():
    args = run_parser(__doc__).parse_args()
    player = Player(directories(args.root, args.scene))
    if not player.fig.canvas.required_interactive_framework:
        raise SystemExit("Replay needs a graphical display. Use 'pixi run -e media render' for files.")
    plt.show()


if __name__ == "__main__":
    main()
