from roblib import *
import random


ax = init_figure(-6, 6, -6, 6)

def draw_amphisbaena(theta):
    draw_tank([0, 0, theta], 'blue', 0.5)
    draw_tank([0, 0, np.pi + theta], 'blue', 0.5)

# Lie algebra generator for rp1
E = np.array([[0, -2], 
              [2,  0]])

theta_0 = -np.pi / 4
P = expm(theta_0 * E)

kp = 5.0
dt = 0.05
t_max = 1.5

while True: 
    theta_target = random.uniform(0, 2 * np.pi)

    # Simulation loop
    for t in np.arange(0, t_max, dt):
        clear(ax)
        
        # Target point
        draw_point(array([[4 * cos(theta_target)], [4 * sin(theta_target)]]), 'red', 0.2)
        
        # Extract orientation from matrix P
        theta_current = np.arctan2(P[1, 0], P[0, 0]) / 2
        draw_amphisbaena(theta_current)

        # Wrap error to ]-pi/2, pi/2]
        diff = theta_target - theta_current
        theta_diff = (diff + np.pi/2) % np.pi - np.pi/2

        # Proportional control
        u = kp * theta_diff
    
        # Integration on Lie group RP1
        dP = expm(dt * u * E)
        P = P @ dP
        
        pause(dt)