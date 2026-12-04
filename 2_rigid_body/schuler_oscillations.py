import numpy as np
import matplotlib.pyplot as plt
from roblib import *  # disponível em https://www.ensta-bretagne.fr/jaulin/roblib.py

def f(x):
    x = x.flatten()
    px, vx, pz, vz = x[0], x[1], x[2], x[3]

    ax = g - (g / r) * px
    az = -(g / r) * pz
    return np.array([[vx], [ax], [vz], [az]])

g = 9.81
r = 10  
dt = 0.005 
x= np.array([[r], [0.0], [1.0], [0.0]])

ech=5
ax=init_figure(r-ech,r+ech,-ech,ech)
for t in arange(0,10//dt) :
    x=x+dt*(0.25*f(x)+0.75*(f(x+dt*(2/3)*f(x)))) # Runge Kutta
    if t%10 == 0:
        clear(ax)
        draw_disk(ax,(0, 0),r,"grey")
        draw_disk(ax,(x[0,0], x[2,0]),0.1,"red")

pause(1)