import numpy as np
from view3dlib import *  # https://www.ensta-bretagne.fr/jaulin/view3dlib.py

def f(x):
    x1, x2, x3 = x.flatten()
    return array([[-x2 * x3], [ x1 * x3], [-x2 - 0.5 * x3]])

# Create the Range Kutta equations
def runge_kutta(x, dt):
    k1 = f(x)
    k2 = f(x + 0.5 * dt * k1)
    k3 = f(x + 0.5 * dt * k2)
    k4 = f(x + dt * k3)
    return x + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

with open("pendule.obj", 'w') as F:  # Visualização em https://3dviewer.net/
    draw_axis(F, 0.05, 5)
    wmax, dw = 6, 0.3
    draw_cylinder(F, diag([1, 1, wmax]), zeros((3, 1)), 'green', 0.8)
    
    # for θ in arange(0, 2 * pi, pi / 10):
    #     for w in arange(-wmax, wmax, dw):
    #         x = expw(θ * array([[0], [0], [1]])) @ array([[1], [0], [w]])
    #         draw_arrow_pv(F, x, 0.3 / (norm(f(x)) + 1) * f(x), 'red')

    x = array([[-1.0], [0.0], [6.0]]) # X0 = [-1, 0, 6]
    dt = 0.05
    t_max = 30

    # Draw the trajectory
    draw_sphere(F, 0.15 * eye(3), x, 'yellow', 1.0) # Initial position

    for t in arange(0, t_max, dt):
        draw_arrow_pv(F, x, 0.3 / (norm(f(x)) + 1) * f(x), 'blue')
        x = runge_kutta(x, dt) # Update x

    draw_sphere(F, 0.15 * eye(3), x, 'blue', 1.0)
