# Ackermann Steering Simulation with PyBullet

A simple 4-wheeled vehicle simulation that demonstrates Ackermann steering geometry using PyBullet physics engine. This project was built as a learning step toward developing an autonomous ground robot.

## What is Ackermann Steering?

When a vehicle turns, each wheel follows a different radius arc. Ackermann geometry ensures that the inner wheel turns at a sharper angle than the outer wheel, so all wheels rotate around a common center point without slipping.

```
tan(δ_inner) = L / (R - d/2)
tan(δ_outer) = L / (R + d/2)
```

- `L` → wheelbase (distance between front and rear axles)
- `d` → track width (distance between left and right wheels)
- `R` → turning radius

## Features

- Ackermann steering angle calculator implemented from scratch
- Real-time keyboard control (W/A/S/D)
- PyBullet physics simulation with gravity
- Clean shutdown with Ctrl+C

## Requirements

```bash
pip install pybullet
```

## Usage

```bash
python ackermann_sim.py
```

## Controls

| Key | Action |
|-----|--------|
| W   | Forward |
| S   | Backward |
| A   | Turn Left |
| D   | Turn Right |
| Ctrl+C | Exit |

## Project Structure

```
ackermann_sim.py   # Main simulation file
README.md          # This file
```

## Future Plans

- Autonomous navigation
- Path planning integration
- Trajectory visualization with Matplotlib
- Custom URDF vehicle model