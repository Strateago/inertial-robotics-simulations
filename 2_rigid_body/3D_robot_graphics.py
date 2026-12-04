from roblib import *  # available at https://www.ensta-bretagne.fr/jaulin/roblib.py
import numpy as np

# EULER ANGLES: phi, theta, psi

# x = [x, y, z, v, phi, theta, psi]
def f(x):
    dx1 = x[3, 0]*cos(x[5, 0])*cos(x[6, 0])
    dx2 = x[3, 0]*cos(x[5, 0])*sin(x[6, 0])
    dx3 = -x[3, 0]*sin(x[5, 0])
    dx4 = u[0, 0]
    R_dot = array([[1, tan(x[5, 0])*sin(x[4, 0]), tan(x[5, 0])*cos(x[4, 0])], [0, cos(x[4, 0]), -sin(x[4, 0])], [0, sin(x[4, 0])/cos(x[5, 0]), cos(x[4, 0])/cos(x[5, 0])]]) @ array([[-0.1*sin(x[4, 0])*cos(x[5, 0])], [x[3, 0]*u[1, 0]], [x[3, 0]*u[2, 0]]])
    dx5 = R_dot[0, 0]
    dx6 = R_dot[1, 0]
    dx7 = R_dot[2, 0]
    return array([[dx1], [dx2], [dx3], [dx4], [dx5], [dx6], [dx7]])

x = array([[0, 0, 5, 2, 0, 0, 0]]).T 
u = array([[1], [0.1], [0.1]]) 
dt = 0.05

ax=axis3D(-20,20,-20,20,0,40)

for t in arange(0, 20, dt):
    clean3D(ax,-20,20,-20,20,0,40)
    draw_axis3D(ax,0,0,0,5*eye(3,3))
    x = x + dt*f(x)
    pos = x[0:3]
    phi, theta, psi = x[4,0], x[5,0], x[6,0]
    v = x[3,0]
    R = eulermat(phi, theta, psi)
    w_r = array([[-0.1 * sin(phi) * cos(theta)], [v * u[1, 0]], [v * u[2, 0]]])
    w_world = R @ w_r
    draw_arrow3D(ax, pos[0,0], pos[1,0], pos[2,0], w_world[0,0], w_world[1,0], w_world[2,0], "red")
    draw_robot3D(ax, pos, R, 'blue', 1)

pause(1)
clean3D(ax,-20,20,-20,20,0,40)

# ROTATION MATRIX

pos = array([[0], [0], [5]])
v = 2.0
R = eye(3)

for t in arange(0, 20, dt):
    clean3D(ax, -20, 20, -20, 20, 0, 40)
    draw_axis3D(ax, 0, 0, 0, 5*eye(3, 3))
    w_r = array([[-0.1 * R[2, 1]], [v * u[1, 0]], [v * u[2, 0]]])
    pos_dot = R @ array([[v], [0], [0]]) 
    v_dot = u[0, 0]
    pos = pos + dt * pos_dot
    v = v + dt * v_dot
    R = R @ expw(w_r * dt) 
    R = projSO3(R)
    w_world = R @ w_r
    draw_arrow3D(ax, pos[0,0], pos[1,0], pos[2,0], w_world[0,0], w_world[1,0], w_world[2,0], "blue")
    draw_robot3D(ax, pos, R, 'red', 1)
    