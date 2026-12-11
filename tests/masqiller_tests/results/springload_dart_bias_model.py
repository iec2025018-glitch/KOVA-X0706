import numpy as np
g=9.81; Mtot=15.377; mu=0.5414; mlift=2.167; Mb=(Mtot-4*mlift)/4; ms=mlift-mu
k=1910.; D=67.; Dl=50.
# coords: zb, p (lift, +down), q (susp, +up). positions: zb, zs=zb-p, zw=zb-p+q
Js=np.array([1.,-1.,0.]); Jw=np.array([1.,-1.,1.]); Jb=np.array([1.,0,0])
M=Mb*np.outer(Jb,Jb)+ms*np.outer(Js,Js)+mu*np.outer(Jw,Jw)
G=-(Mb*Jb+ms*Js+mu*Jw)*g     # generalized gravity
for h in (0.002,0.001,0.0005):
  for lift_aug in (False,True):
    A=M.copy(); A[2,2]+=h*D+h*h*k
    if lift_aug: A[1,1]+=h*Dl
    # unknowns: S=spring force (tau_q = -S), Lc contact force, Ll lift force
    # eq: A^-1 (G + [0,0,-S]) + M^-1 (Jw Lc + e1 Ll) = 0
    Ai=np.linalg.inv(A); Mi=np.linalg.inv(M)
    e1=np.array([0,1.,0])
    # linear in [S,Lc,Ll]
    cols=np.column_stack([Ai@np.array([0,0,-1.]), Mi@Jw, Mi@e1])
    S,Lc,Ll=np.linalg.solve(cols,-Ai@G)
    print(f"Ll={Ll:.2f} Ll+2.167g={abs(Ll)+mlift*g:.2f} h={h*1e3:.1f}ms liftaug={lift_aug}: contact {Lc:.2f} N, spring {S:.2f} N (true sprung {(Mb+ms)*g:.2f}), W_formula={S+mu*g:.2f}, sum4={4*(S+mu*g):.1f}, q={S/k-0.0192053:+.5f}")
