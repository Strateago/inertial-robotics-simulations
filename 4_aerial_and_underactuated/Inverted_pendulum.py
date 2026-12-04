from sympy import *

def Symb_build():
    t = symbols('t')
    mr,mc,g,l= symbols('mr mc g l')
    u = Function('u')('t')
    s, theta = Function('s')('t'), Function('theta')('t')
    ds, dtheta = Function('ds')('t'), Function('dtheta')('t')
    dds, ddtheta = Function('dds')('t'), Function('ddtheta')('t')

    Ep = mr*g*l*cos(theta)
    Ek = (mc*ds**2 + mr*((ds-l*dtheta*cos(theta))**2 + (l*dtheta*sin(theta))**2))/2

    L = Ek - Ep
    L = Matrix([L])
    print('Lagrangian: ', L, end='\n\n')

    q = Matrix([s, theta])
    dq = Matrix([ds,dtheta])
    S = (diff(L.jacobian(dq), t) - L.jacobian(q)).T - Matrix([[u],[0]])
    S = S.subs({diff(s,t): ds, diff(theta,t): dtheta, diff(ds,t): dds, diff(dtheta,t): ddtheta})
    print('s: ', S, end='\n\n')

    ddq = Matrix([dds,ddtheta])
    M = S.jacobian(ddq)
    b = S.subs({dds:0, ddtheta:0})
    dds, ddtheta = list((-M.inv() * b))
    dds = simplify(dds)
    ddtheta = simplify(ddtheta)
    print('dds: ', dds)
    print('ddtheta: ', ddtheta)

    return lambdify((s, theta, ds, dtheta, u, mr, mc, g, l), [ds, dtheta, dds, ddtheta])

flamb = Symb_build()

from roblib import *

def draw_invpend(ax,x,col='blue'): #inverted pendulum
    clear(ax)
    s,θ=x[0,0],x[1,0]
    draw_box(ax,s-0.7,s+0.7,-0.25,0,col)
    plot( [s,s-sin(θ)],[0,cos(θ)],'magenta', linewidth = 2)

def f(x, u):
    s, θ, ds, dθ = x.flatten()
    ds, dθ, dds, ddθ = flamb(s, θ, ds, dθ, u, mr, mc, g, l)
    return array([[ds],[dθ],[dds],[ddθ]])

mc,l,g,mr=5,1,9.81,1
x = array([[0,2,0,0]]).T
dt = 0.01
ax=init_figure(-3,3,-3,3)
for i in arange(0, 5, dt):
    draw_invpend(ax,x)
    u = 1
    x = x + dt*f(x,u)/2 + dt*f(x+dt*f(x,u)/2,u)/2
pause(1)