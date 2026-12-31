# Running the 2D simulations

[Three papers and demos](README.md) · [Model details](METHOD.md) · [Planning benchmarks](output/benchmark/README.md)

## Run the examples

After [setting up the project](README.md#setup), run these commands from the repository root.

```sh
pixi run demo --scene junction --out tmp/turn
pixi run demo --scene local --out tmp/local
pixi run demo --scene corridor --out tmp/corridor
pixi run demo --scene comfort --subject H2 --out tmp/h2 --verbose
pixi run demo --scene comfort --subject H1 --out tmp/h1
pixi run demo --scene door --out tmp/door
```

Run `pixi run demo` with no arguments to simulate all five scenes in `output/`. Use a separate `--out` directory to preserve earlier results.

## Replay a run

The [desktop viewer](scripts/replay.py) reads the simulation logs. It requires a graphical display. For headless systems, use [video export](#replay-tests-and-video-export).

```sh
pixi run replay
pixi run replay --scene corridor
pixi run replay tmp/turn
```

The solid trail follows the robot and the dotted trail follows the person. A dashed curve shows slack and a cross marks the goal. Click the lower plot to seek.

| Key | Action |
|---|---|
| Space / Home | Play or pause / return to the start |
| ← / → | Jump to the preceding or following mode change |
| ↓ / ↑ | Change playback speed between 0.25× and 4× |
| Tab | Cycle through scenes in the selected directory |
| L / P / R / D | Toggle LiDAR, predictions, the route or collision disks |

## Command-line options

| Option | Values | Default |
|---|---|---|
| `--scene` | `junction`, `local`, `corridor`, `comfort`, `door`, `both` (local and corridor), `all` | `all` |
| `--subject` | `H1` or `H2` for the simulated human response in the comfort scene | `H2` |
| `--out` | Directory for simulation logs, scene geometry and summaries | `output` |
| `--verbose` | Print planning decisions | Off |

Use `pixi run demo --help` for the argument list. The program exits with code 0 when all goals are reached, 2 for a missed goal and 1 for an exception.

## Recorded results

All five runs reached their goals. During the [tight turn](output/geometric/junction.gif), the person remains stationary while the leash is slack from 8.24 to 11.54 s. The robot reduces its distance from the person to 0.69 m before restoring full tension. Times below are simulated durations. The [timing report](output/benchmark/README.md) gives wall-clock solver times. Goal error refers to the person for comfort planning and to the robot in the other scenes. Clearances are measured from body edges to the actual obstacles. A minimum of 5 cm is required. Door transitions include arrival inside the room.

| Run | Time | Goal error | Robot clearance | Person clearance | Mode changes |
|---|---:|---:|---:|---:|---:|
| Tight turn | 18.50 s | 7.9 cm | 7.5 cm | 19.0 cm | 2 |
| Local obstacles | 10.24 s | 6.6 cm | 11.0 cm | 7.7 cm | 1 |
| LiDAR corridor | 38.94 s | 7.1 cm | 7.7 cm | 7.3 cm | 2 |
| Comfort, H2 | 16.40 s | 11.0 cm | 11.1 cm | 20.2 cm | 4 |
| Door | 39.72 s | 8.4 cm | 7.8 cm | 7.8 cm | 3 |

## Inspect or modify a run

The simulator stores each run under `geometric/<scene>/` or `experiments/<scene>/` in the output directory. For example, `tmp/turn/geometric/junction/events.csv` lists the mode changes in the junction example.

| File | Contents |
|---|---|
| `events.csv` | Initial mode and time of each applied transition |
| `trajectory.csv` | Body poses, clearances and model-specific states |
| `plans.csv` | Selected prediction horizons, costs and branch counts |
| `waypoints.csv` | Task waypoints or the route from the global planner, where applicable |
| `lidar.csv` | Sensor pose and 720 ranges in metres, counterclockwise from robot yaw in 0.5° increments |
| `scene.json` | Map dimensions, obstacles, goal, body geometry and sensor range |
| `summary.json` | Goal status, duration, minimum clearances and model-specific metrics |

For the door handoff, compare `guide_held` and `door_handle_held` in `trajectory.csv`. The fields `guide_tip_x_m` and `guide_tip_y_m` track the free guide handle while the person moves independently.

Edit [hybrid settings](model/settings.json) or [comfort settings](model/comfort.json) to change model parameters, bounds and weights. The next `pixi run demo` regenerates the solvers automatically. Use `pixi run build` to compile without running a simulation. Scene definitions live in [world.cpp](src/world.cpp), [comfort_sim.cpp](src/comfort_sim.cpp) and [door.cpp](src/door.cpp). The [method notes](METHOD.md) distinguish the equations from the simulation choices, including fitted parameters, obstacle checks and the scripted door motion.

## Tests

The test task builds the project and runs eight C++ tests covering dynamics, sensing, trajectories, gait transitions and the door state machine.

```sh
pixi run test
```

### Replay tests and video export

The [exporter](scripts/render.py) uses the same Matplotlib plots as the viewer. The optional `media` environment includes FFmpeg. Run the full demo before testing or rendering all five scenes.

```sh
pixi run demo
pixi run -e media test-replay
pixi run -e media render
```

The last command updates the MP4 videos, stills and README animations in `output/`. To render a single run elsewhere, use `pixi run -e media render tmp/turn`. Add `--stills` to export only PNG figures.

The corridor and door videos play at 2× speed. The others play at 1×. The GIFs slow down during the turn, the H2 pause and the door handoff. Their clocks show simulation time. Before exporting the junction GIF, the renderer verifies that the person stays within 10 µm of the initial position throughout the slack interval.
