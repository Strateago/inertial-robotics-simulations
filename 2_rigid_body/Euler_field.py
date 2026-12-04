from view3dlib import * # https://www.ensta-bretagne.fr/jaulin/view3dlib.py

def f(w):
    w = w.flatten()
    return (-inv(I)@cross(w, I@w)).reshape(3, 1)

def rk4(w, dt):
    k1 = f(w)
    k2 = f(w + dt/2*k1)
    k3 = f(w + dt/2*k2)
    k4 = f(w + dt*k3)
    return w + dt/6*(k1 + 2*k2 + 2*k3 + k4)

E0 = 10
I = diag([1, 2, 3])
t = 20
dt = 0.01
k_max = t//dt

with open("euler_field.obj", 'w') as F: # Visualisation on https://3dviewer.net/
    A = diag(sqrt(2*E0/diag(I)))
    draw_sphere(F, A, zeros((3, 1)), 'green', 0.7)
    draw_axis(F, 0.05, 5)

    # vector field
    for lat in arange(-pi/2 + pi/24, pi/2, pi/12):
        for lon in arange(0, 2*pi, pi/12):
            w = A@array([[cos(lat)*cos(lon)], [cos(lat)*sin(lon)], [sin(lat)]])
            draw_arrow_pv(F, w, 0.5/(norm(f(w)) + 1)*f(w), 'blue')

    # RK with w0 = (2, sqrt(2), 0)
    w0 = array([[4], [sqrt(2)], [0]])
    draw_arrow_pv(F, w0, 0.15/(norm(f(w0)) + 1)*f(w0), 'red')
    for k in arange(0, k_max/5):
        w0 = rk4(w0, dt)
        if k % 2 == 0:
            draw_arrow_pv(F, w0, 0.15/norm(f(w0))*f(w0), 'red')

    # RK with w0 = (0.01, sqrt(10), 0)
    w0 = array([[0.01], [sqrt(10)], [0]])
    draw_arrow_pv(F, w0, 0.15/(norm(f(w0)) + 1)*f(w0), 'orange')
    for k in arange(0, k_max):
        w0 = rk4(w0, dt)
        if k % 2 == 0:
            draw_arrow_pv(F, w0, 0.15/norm(f(w0))*f(w0), 'orange')
