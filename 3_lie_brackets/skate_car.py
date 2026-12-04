from roblib import *

def draw_snake(x, u):
    mx, my, theta, v, alpha, beta = list(x[0:6, 0])
    M0 = array([[ 0,  -0.3, 0.3, 0,   0,   -0.3, 0.3, 0,   0, 1],
                [-0.4, -0.4, -0.4, -0.4, 0.4, 0.4, 0.4, 0.4, 0, 0]])
    M0 = add1(M0)
    W = array([[-0.4, 0.4], [0, 0], [1, 1]])
    R1 = tran2H(mx, my) @ rot2H(theta)
    M1 = R1 @ M0
    skate = R1 @ tran2H(1, 0) @ rot2H(beta) @ W
    M2 = R1 @ rot2H(alpha) @ tran2H(-1, 0) @ M0
    plot2D(M1, 'blue')
    plot2D(skate, 'magenta')
    plot2D(M2, 'black')

def f(x, u):
    mx, my, theta, v, alpha, beta = list(x[0:6, 0])
    u1, u2 = list(u[0:2, 0])
    x_dot     = v * cos(theta)
    y_dot     = v * sin(theta)
    theta_dot = v * beta
    v_dot     = -(beta + sin(alpha)) * u2
    alpha_dot = -v * (beta + sin(alpha))
    beta_dot  = u1
    
    return array([[x_dot], [y_dot], [theta_dot], [v_dot], [alpha_dot], [beta_dot]])

s = 10
ax = init_figure(-s, s, -s, s)
x = array([[0.0], [0.0], [2.0], [1.0], [0.0], [0.0]]) # x, y, θ, v, alpha, beta

dt = 0.01
delta = 1       
omega = 2 * pi / delta

a = [0.0, -2]           
amp = sqrt(4 * pi * abs(a[1]) / delta)

for t in arange(0, 10, dt):
    u1 = a[0] + amp * cos(omega * t)
    u2 = sign(a[1]) * amp * sin(omega * t)
    u = array([[u1], [u2]])
    x = x + f(x, u) * dt
    
    clear(ax)
    draw_snake(x, u)
    pause(0.001)            

show()