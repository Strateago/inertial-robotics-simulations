from view3dlib import *

def draw_pose(x1,x2,x3):
    R1 = expm(x1 * adjoint(array([[0], [0], [1]])))
    R2 = expm(x2 * adjoint(array([[0], [1], [0]])))
    R3 = expm(x3 * adjoint(array([[1], [0], [0]])))
    r3 = r1 + r2 * cos(x2)
    v = array([[r3], [0], [r2 * sin(-x2)]])
    R=R1@R2@R3@ expm((pi/2)*adjoint(array([0,0,1])))@ expm((pi/2)*adjoint(array([1,0,0])))
    draw_car(F, 0.4 * R, R1@v, 'red', 1)

def f(x):
    x1, x2, x3 = x.flatten()
    r3 = r1 + r2 * cos(x2)
    return array([cos(x3)/r3, -sin(x3)/r2, u + sin(x2)*cos(x3)/r3])

def update_state(x):
    dx = f(x)
    return x + dt * dx

dt = 0.1
r1, r2 = 10, 6
u = 0.1
t = 100
k_max = t/dt

# initial state
x = array([0, 0, 0])

with open("car.obj", 'w') as F:
    draw_pose(x[0], x[1], x[2])
    draw_axis(F,0.05,r1+2)
    draw_torus0(F,r1,r2,'green',1)

    for k in range(int(k_max)):
        x = update_state(x)
        if k%20 == 0:
            draw_pose(x[0], x[1], x[2])
