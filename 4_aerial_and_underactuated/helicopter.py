from roblib import *
ax=figure3D()


m,g,l=10,9.81,2
ω1,ω2=100,100
β1,β4=0.02,0.002
β2,β3=β1/10,β1/10
δ1=β1/5
B=array([[β1*ω1**2,0,0,0],[0,β2*ω1**2,0,0],[0,0,β3*ω1**2,0],[-δ1*ω1**2,0,0,-β4*l*ω2**2]])
I=array([[10,0,0],[0,20,0],[0,0,20]])
dt = 0.01

def draw_helico3D(ax,p,R,α,l):
    Ca1=hstack((circle3H(0.7*l),[[0.7*l,-0.7*l],[0,0],[0,0],[1,1]])) # the disc + the blade
    Ca2=hstack((circle3H(0.2*l),[[0.2*l,-0.2*l],[0,0],[0,0],[1,1]])) # the disc + the blades
    T = tran3H(p[0,0],p[1,0],p[2,0]) @ ToH(R)
    C1= T @ tran3H(0,0,-l/4) @eulerH(0,0,-α[0,0])@Ca1
    C2= T @ tran3H(-l,0,0)@eulerH(pi/2,0,0) @eulerH(0,0,α[1,0])@Ca2
    M = T @ add1(array([[-l,0,0],[0,0,0],[0,0,-l/4]]))
    draw3H(ax,M,'black',True,-1)  #body
    draw3H(ax, C2, 'green', True,-1)
    draw3H(ax, C1, 'blue', True, -1)
    pause(0.001)

def clock_helico(p,R,vr,wr,u):
    τ=B@u
    p=p+dt*R@vr
    vr=vr+dt*(-adjoint(wr)@vr+inv(R)@array([[0],[0],[g]])+array([[0],[0],[-τ[0,0]/m]]))
    R=R@expw(dt*wr)
    wr=wr+dt*(inv(I)@(-adjoint(wr)@I@wr+τ[1:4].reshape(3,1)))
    return p,R,vr,wr

def positioneur(pd, dpd, ddpd, alpha1, alpha0, p, R, vr, wr):
    dvr = R.T @ ddpd - adjoint(wr) @ vr + alpha1 * (R.T @ dpd - vr) + alpha0 * (R.T @ (pd - p))
    t0 = -m * (dvr - R.T @ array([[0],[0],[g]]) + adjoint(wr) @ vr)[2,0]
    return t0

def rotation(Rd, R, wr, k1, k2):
    wd = k1 * (R.T @ logw(Rd @ R.T)).real      # .real : logm pode devolver tipo complexo
    dwd = k2*(wd - wr)
    t1, t2, t3 = (I @ dwd + adjoint(wr)@I@wr).flatten()
    return t1,t2,t3

def command(t0, t1, t2, t3):
    u = inv(B) @ array([[t0], [t1], [t2], [t3]])
    return u


alpha1, alpha0 = 4, 4
k1, k2 = 20, 40
r = 3   

p = array([[0],[0],[-10]])
R = eye(3)
vr = array([[13], [0], [0]])
wr = array([[0], [0], [0]])
α=array([[0,0]]).T

pd = p.copy() 
θ, v = 0, 13.0
for t in arange(0,2,dt):
    Ω = v/r if (θ<2*pi) else 0
    T = array([[cos(θ)],[0],[-sin(θ)]])
    N = array([[-sin(θ)],[0],[-cos(θ)]])
    dpd  = v*T
    ddpd = -g*sin(θ)*T + Ω*v*N
    Rd   = eulermat(0,θ,0)

    t0 = positioneur(pd, dpd, ddpd, alpha1, alpha0, p, R, vr, wr)
    t1,t2,t3 = rotation(Rd, R, wr, k1, k2)
    u = command(t0, t1, t2, t3)
    p, R, vr, wr = clock_helico(p, R, vr, wr, u)

    pd = pd + dt*dpd
    v  = v - dt*g*sin(θ) if (θ<2*pi) else 0
    θ  = min(θ + dt*Ω, 2*pi)

    clean3D(ax, -20, 20, -20, 20, 0, 40)
    draw_helico3D(ax,p,R,α,5*l)
    α = α + dt * 30 * array([[ω1],[ω2]])
pause(10)