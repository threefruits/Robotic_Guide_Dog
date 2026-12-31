# Robotic guide dog planning

This repository contains refactored C++ implementations of the planners from our work on robotic guide dogs. Both planners use [acados](https://github.com/acados/acados/tree/v0.6.2), a modern framework for solving nonlinear optimal control problems.

| Paper | Demonstration |
|---|---|
| [Robotic Guide Dog: Leading a Human with Leash-Guided Hybrid Physical Interaction](https://arxiv.org/abs/2103.14300) | [Hybrid leash planning](#1-hybrid-leash-planning) |
| [Quadruped Guidance Robot for the Visually Impaired: A Comfort-Based Approach](https://arxiv.org/abs/2203.03927) | [Comfort-based guidance](#2-comfort-based-guidance) |
| [CANINE: Coaching Visually Impaired Users for Interactive Navigation with a Robot Guide Dog](https://arxiv.org/abs/2605.19501) | [CANINE door passage](#3-canine-door-passage) |

## Setup

If you do not already have Pixi, install it once and make it available in the current shell.

```sh
curl -fsSL https://pixi.sh/install.sh | sh
export PATH="$HOME/.pixi/bin:$PATH"
```

From the repository root, install the locked environment, build the solvers and run the eight C++ tests.

```sh
pixi install --locked
pixi run build
pixi run test
```

The first build requires network access to fetch acados v0.6.2, BLASFEO, HPIPM and the template renderer. Pixi supplies the compilers on Linux, including Ubuntu. Other platforms use the system C and C++17 compilers.

Run `pixi run demo` to simulate all five scenes, then `pixi run replay` to view the results. For an individual example, pass its output directory to the viewer, e.g. `pixi run replay tmp/turn`.

[Command-line options and video export](RUNNING.md) · [Model details](METHOD.md) · [Planning benchmarks](output/benchmark/README.md)

## 1. Hybrid leash planning

**Taut → slack → taut.** At the [junction](output/geometric/junction/switches.png), the robot turns while the person stands still from 8.24 to 11.54 s. The [local planner](src/local.cpp) chooses when to release and restore tension. In the corridor, [A*](src/global.cpp) finds a route on a map built from simulated [2D LiDAR](src/world.cpp) scans.

![The person stands still while the robot turns on a slack leash. Both move again once the leash is taut.](output/geometric/junction.gif)

```sh
pixi run demo --scene junction --out tmp/turn
pixi run demo --scene local --out tmp/local
pixi run demo --scene corridor --out tmp/corridor
```

**Mean planning time** was 128.17 ms for the [tight turn](output/geometric/junction.mp4), 72.04 ms for [local obstacles](output/geometric/local.mp4) and 131.71 ms for the [corridor](output/geometric/corridor.mp4). All 225 calls finished within their simulated control intervals.

## 2. Comfort-based guidance

**Walk → stand → walk.** The [two controllers](src/comfort_mpc.cpp) plan human motion and traction force, then track the robot trajectory. In the [H2 run](output/experiments/comfort.mp4), the force falls just below 9 N. The person pauses from 14.80 to 15.20 s while the robot repositions.

![The person pauses at the bend while the robot changes direction, then resumes walking.](output/experiments/comfort.gif)

```sh
pixi run demo --scene comfort --subject H2 --out tmp/h2
```

**Mean planning time** was 44.29 ms for human motion and 0.80 ms for robot tracking. One of 123 human planning calls exceeded the 400 ms update interval. Use `--subject H1` for the other response model.

## 3. CANINE door passage

**Approach → open → enter.** This example reconstructs only the [CANINE planner and door state machine](src/door.cpp). The robot parks at **45° to the wall**, placing the person 0.60 m from the lever. Planning pauses while the [simulated person](METHOD.md#door-passage) releases the guide handle, opens the door and takes the guide back. Entry planning starts once the person is ready and LiDAR confirms a clear passage.

![The robot stops at a 45-degree angle to the wall, waits for the person to open the door and grasp the guide handle again, then leads them through the doorway.](output/experiments/door.gif)

```sh
pixi run demo --scene door --out tmp/door
```

**Mean planning time** was 4.28 ms per decision during the approach and entry phases. In the [door demonstration](output/experiments/door.mp4), the robot computes its first entry plan at 21.78 s.
