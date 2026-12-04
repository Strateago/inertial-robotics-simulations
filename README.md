# Inertial robotics simulations (Python)

Simulations of robots moving on manifolds and of rigid bodies in 3D, written as weekly exercises for the *Inertial robotics* course at ENSTA (Brest), September to November 2026. The models follow L. Jaulin's course; the simulations, controllers and figures are my own.

| Hexarotor tracking a moving platform (pose on SO(3)) | Helicopter flying a vertical loop |
|---|---|
| ![Hexarotor](docs/hexarotor.gif) | ![Helicopter](docs/helicopter.gif) |
| **Dzhanibekov effect** (free rigid body, intermediate-axis instability) | **Snakeboard-like "skate car"** driven by oscillating inputs |
| ![Dzhanibekov effect](docs/dzhanibekov.gif) | ![Skate car](docs/skate_car.gif) |

## Contents

**1. Kinematics on manifolds** (`1_kinematics_on_manifolds/`)
- `Car_on_sphere.py`: car on the plane, then the same car driving on a sphere, with its orientation integrated directly on SO(3) (`R ← R·exp(dt·ω)`).
- `Car_on_the_torus.py`: car on a torus, state on the torus angles plus heading; exported as a 3D model.

  <img src="docs/car_on_torus.png" width="320" alt="Car trajectory on a torus">
- `Immersion.py`: a damped pendulum immersed in ℝ³ (its state space is a cylinder), integrated with RK4.
- `Amphisbaena.py`: a double-headed vehicle whose orientation lives on RP¹, controlled with a proportional law and integrated with the matrix exponential of the Lie algebra generator.

**2. Rigid body** (`2_rigid_body/`)
- `Dzhanibekov_effect.py`: Euler's equations for a free rigid body (RK4); spinning around the intermediate axis makes the body flip periodically.
- `Euler_field.py`: the angular-velocity vector field on the energy ellipsoid, with two trajectories, one starting near the intermediate (unstable) axis.
- `3D_robot_graphics.py`: a 3D robot simulated twice, once with Euler angles and once with a rotation matrix on SO(3) re-projected at each step.
- `schuler_oscillations.py`: simulation of Schuler oscillations around a point on the surface of a spherical body.

**3. Lie brackets** (`3_lie_brackets/`)
- `lie_bracket_control.py`: a unicycle moved in a direction it cannot drive in directly, using fast oscillating inputs (Lie bracket motion).
- `skate_car.py`: a snakeboard-like vehicle that moves forward only through oscillations of its two inputs.

**4. Aerial and underactuated robots** (`4_aerial_and_underactuated/`)
- `hexarotor.py`: fully actuated hexarotor with a position loop and an attitude loop on SO(3) (error through the log map), tracking a platform that moves and rotates.
- `helicopter.py`: helicopter model (main and tail rotor) with a position controller and an attitude controller, flying a vertical loop.
- `Inverted_pendulum.py`: cart-pole equations derived with SymPy from the Lagrangian, then simulated.

## Run

Requires Python 3 with NumPy, SciPy, Matplotlib and SymPy, plus Jaulin's helper libraries placed next to the scripts:
[`roblib.py`](https://www.ensta-bretagne.fr/jaulin/roblib.py) and [`view3dlib.py`](https://www.ensta-bretagne.fr/jaulin/view3dlib.py) (MIT license).

```bash
python3 4_aerial_and_underactuated/hexarotor.py
```

Scripts that use `view3dlib` write a `.obj` file; open it at [3dviewer.net](https://3dviewer.net/) to see the 3D scene.

## Stack

Python · NumPy · SciPy · SymPy · Matplotlib · Lie groups (SO(3), RP¹) · rigid-body dynamics
