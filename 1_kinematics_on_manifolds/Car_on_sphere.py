import numpy as np
from view3dlib import *  # https://www.ensta-bretagne.fr/jaulin/view3dlib.py

# Part 1: Car on the Plane -> Manifold Space: R^2 x S^1 x R^1

x1, x2, x3, x4 = 0.0, 0.0, 0.0, 0.0
ax = init_figure(-40, 50, -5, 90)

dt = 0.1
t_max = 200.0

for t in np.arange(0, t_max, dt):
    # Control inputs
    u1 = 0.1 * np.cos(0.1 * t) + 0.02
    u2 = 1.0 - x4
    
    # Equations
    dx1 = x4 * np.cos(x3)
    dx2 = x4 * np.sin(x3)
    dx3 = u1
    dx4 = u2
    
    # Euler
    x1 += dt * dx1
    x2 += dt * dx2
    x3 += dt * dx3
    x4 += dt * dx4
    
    # Draw car
    draw_tank(np.array([[x1], [x2], [x3]]), 'darkblue', 0.6)

pause(5)

# Part 2 and 3: Car on the Sphere -> Manifold Space: SO(3) x R^1

r = 20.0
R = np.eye(3)  # Orientation matrix in SO(3)

with open("car.obj", 'w') as F:  # Visualization on https://3dviewer.net/
    draw_axis(F, 0.05, r + 2)
    draw_sphere(F, r * np.eye(3), np.zeros((3, 1)), 'cyan', 0.3)
    
    for t in np.arange(0, t_max, dt):
        # Inputs
        u1 = 0.1 * np.cos(0.1 * t) + 0.02
        u2 = 1.0 - x4
        
        # 3D position vector on top of the sphere
        p = R @ np.array([[0.0], [0.0], [r]])
        
        # Draw car on sphere
        draw_car(F, R, p, 'red', 1.0)
        
        # Rotation vector
        wr = np.array([[0.0], [-x4 / r], [u1]])
        
        # Update orientation
        R = R @ expw(dt * wr)
        
        # Update speed
        x4 += dt * u2