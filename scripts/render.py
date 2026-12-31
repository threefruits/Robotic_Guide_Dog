"""Export stills, videos and README animations from simulation logs."""

from pathlib import Path
from subprocess import PIPE, Popen
from tempfile import TemporaryDirectory

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt

from .replay import Run, View, directories, draw_map, run_parser

# Mode of interest and the playback rates before, during and after it.
CLIPS = {
    "junction": ("Slack", (2, 1, 2)),
    "comfort": ("Stand", (2, 0.32, 2)),
    "door": ("Open door", (3.5, 1.5, 3.5)),
}


def clip_times(run, fps):
    mode, speeds = CLIPS[run.name]
    interval = run.interval(mode)
    if not interval:
        raise ValueError(f"No {mode} interval in {run.name}")
    start, end = interval
    if run.name == "junction":
        points = run.human[(run.times >= start) & (run.times <= end)]
        if np.max(np.linalg.norm(points - run.sample(start).human, axis=1)) >= 1e-5:
            raise ValueError("The person moved during slack")
    stops = [0, start, end, run.duration]
    for a, b, speed in zip(stops, stops[1:], speeds):
        yield from np.linspace(a, b, int(np.ceil((b - a) * fps / speed)), endpoint=False)
    yield run.duration


def encode(view, ext):
    run = view.run
    target = run.folder.parent / (run.name + ext)
    if ext == ".gif":
        fps = 20
        times = clip_times(run, fps)
        # The monochrome first frame supplies a palette for the entire clip.
        filters = (
            "scale=960:576:flags=lanczos,format=gray,split[a][b];"
            "[a]trim=end_frame=1,palettegen=max_colors=64[p];[b][p]paletteuse=dither=none"
        )
        options = ["-filter_complex", filters, "-loop", "0", "-final_delay", "85"]
    else:
        fps = 30
        speed = 2 if run.name in ("corridor", "door") else 1
        times = (np.arange(0, run.duration / speed + 2, 1 / fps) - 0.5) * speed
        options = [
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "16",
            "-preset",
            "fast",
            "-threads",
            "4",
            "-movflags",
            "+faststart",
        ]
    canvas = view.fig.canvas
    width, height = canvas.get_width_height()
    with TemporaryDirectory(dir=target.parent) as tmp:
        path = Path(tmp) / target.name
        command = [
            "ffmpeg",
            "-v",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgba",
            "-s",
            f"{width}x{height}",
            "-framerate",
            str(fps),
            "-i",
            "-",
            *options,
            path,
        ]
        with Popen(command, stdin=PIPE) as ffmpeg:
            for t in times:
                view.seek(t)
                canvas.draw()
                ffmpeg.stdin.write(canvas.buffer_rgba())
        if ffmpeg.returncode:
            raise RuntimeError(f"FFmpeg failed for {target}")
        path.replace(target)
    print(target, flush=True)


def strip(run):
    if run.name == "junction":
        start, end = run.interval("Slack")
        length = run.frames["length_m"]
        shortest = np.argmin(np.where((run.times >= start) & (run.times < end), length, np.inf))
        times = [start - 0.2, run.times[shortest], end + 0.65]
        titles = [run.mode(t) for t in times]
        name, size = "switches.png", (19.8, 7.12)
    elif run.door:
        f = run.frames
        start, end = run.interval("Open door")
        pulling = f["door_angle_rad"] >= np.pi / 4
        free = (f["door_angle_rad"] > 1.5) & (f["door_handle_held"] == 0) & (f["guide_held"] == 0)
        times = [start, run.times[pulling][0], run.times[free][0] + 0.05, end]
        titles = ["Parked at 45°", "Pulling the door", "Lever released", "Entry plan"]
        name, size = "handoff.png", (16.4, 5.48)
    else:
        return

    fig, axes = plt.subplots(1, len(times), figsize=size, layout="constrained")
    for ax, title, t in zip(axes, titles, times):
        _, reading = draw_map(ax, run, t, {"prediction"} if title == "Entry plan" else set())
        if run.door:
            x, y = run.scene["hinge_m"]
            ax.set(xlim=(x - 2.45, x + 0.8), ylim=(y - 0.85, y + 3))
        ax.set_title(title, weight="bold", size=20)
        ax.set_xlabel(f"{t:.2f} s" + ("" if run.door else f"     {reading}"), size=17)
    fig.savefig(run.folder / name, dpi=100)
    plt.close(fig)


def render(folder, stills):
    run = Run(folder)
    view = View(plt.figure(figsize=(15, 9), dpi=100), run)
    featured = run.interval(CLIPS[run.name][0]) if run.name in CLIPS else None
    view.seek(np.mean(featured) if featured else 0.62 * run.duration)
    view.fig.savefig(folder / "preview.png")
    view.seek(run.duration)
    view.fig.savefig(folder / "finish.png")
    if featured:
        strip(run)
    if not stills:
        if featured:
            encode(view, ".gif")
        encode(view, ".mp4")
    plt.close(view.fig)


def main():
    parser = run_parser(__doc__)
    parser.add_argument("--stills", action="store_true")
    args = parser.parse_args()
    for folder in directories(args.root, args.scene):
        render(folder, args.stills)


if __name__ == "__main__":
    main()
