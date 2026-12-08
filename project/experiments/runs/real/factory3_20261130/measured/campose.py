"""Camera pose of the sheet photo from the four boxes (base and top corners). Claude, 2026-11-30."""
import numpy as np, json
W,H=3024,4032
P=[ # box, x, y, z (m, drawing frame), px, py
("M1",.2065,.764,0,1915.5,843.5),("M1",.2065,.866,0,2051,849),("M1",.0735,.764,0,1908.5,672),
("M1",.0735,.764,.175,1979,522),("M1",.0735,.866,.175,2123,529),("M1",.2065,.764,.175,1986,710.5),("M1",.2065,.866,.175,2128.5,717),
("M2",.5135,.764,0,1929.5,1270.5),("M2",.6465,.764,0,1935,1450.5),("M2",.6465,.866,0,2074,1450),
("M2",.5135,.764,.175,2006.5,1176),("M2",.5135,.866,.175,2153.5,1178.5),("M2",.6465,.764,.175,2011,1374),("M2",.6465,.866,.175,2158,1375.5),
("M3",1.3535,.764,0,1978.5,2442),("M3",1.4865,.764,0,1986,2632),("M3",1.3535,.866,0,2120,2438),
("M3",1.3535,.764,.175,2062,2466),("M3",1.3535,.866,.175,2211,2464),("M3",1.4865,.764,.175,2069,2675),("M3",1.4865,.866,.175,2221,2671.5),
("RACK",1.809,.0535,0,891.5,3194.5),("RACK",1.809,.1865,0,1094.5,3181.5),
("RACK",1.809,.0535,.175,868,3294.5),("RACK",1.809,.1865,.175,1088,3282),("RACK",1.911,.1865,.175,1091,3453),("RACK",1.911,.0535,.175,869.5,3468)]
def rod(r):
    t=np.linalg.norm(r)
    if t<1e-12: return np.eye(3)
    k=r/t; K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
    return np.eye(3)+np.sin(t)*K+(1-np.cos(t))*K@K
def proj(p,X):
    Y=X@rod(p[:3]).T+p[3:6]; u=Y[:,:2]/Y[:,2:3]; r2=(u**2).sum(1,keepdims=True)
    return u*(1+p[7]*r2)*p[6]+np.array([W/2,H/2])
def ray(p,px):
    """pixel -> point on the paper (z = 0)"""
    d=(np.asarray(px,float)-[W/2,H/2])/p[6]; u=d.copy()
    for _ in range(8): u=d/(1+p[7]*(u**2).sum(-1,keepdims=True))
    R=rod(p[:3]); D=np.c_[u,np.ones(len(u))]@R; C=-R.T@p[3:6]
    s=-C[2]/D[:,2]; return (C+D*s[:,None])[:,:2]
def fit(rows,free_f=True,k1=True,p0=None):
    X=np.array([r[1:4] for r in rows],float); U=np.array([r[4:6] for r in rows],float)
    # start: camera above the sheet. image right = +y, image down = +x, depth = -z
    R0=np.array([[0,1,0],[1,0,0],[0,0,-1.]]); th=np.pi; ax=np.array([1,1,0])/np.sqrt(2)
    p=np.r_[ax*th,0,0,0,2795.,0.] if p0 is None else p0.copy()
    if p0 is None: p[3:6]=-R0@np.array([.95,.45,0])+[0,0,1.9]
    free=[0,1,2,3,4,5]+([6] if free_f else [])+([7] if k1 else [])
    lam=1e-3
    def res(q): 
        e=(proj(q,X)-U).ravel(); return e
    e=res(p)
    for it in range(300):
        J=np.zeros((len(e),len(free)))
        for j,i in enumerate(free):
            h=1e-6 if i!=6 else 1e-2; q=p.copy(); q[i]+=h; J[:,j]=(res(q)-e)/h
        w=1/np.sqrt(1+(e/4)**2); A=J*w[:,None]; b=e*w; M=A.T@A
        d=np.linalg.solve(M+lam*np.diag(np.diag(M)),-A.T@b); q=p.copy(); q[free]+=d; e2=res(q)
        if np.sum(np.sqrt(1+(e2/4)**2))<np.sum(np.sqrt(1+(e/4)**2)): 
            p,e,lam=q,e2,lam/3
            if np.abs(d).max()<1e-10: break
        else: lam*=4
        if lam>1e12: break
    return p,e.reshape(-1,2)
if __name__=="__main__":
    for ff,k in ((False,False),(True,False),(True,True)):
        p,e=fit(P,ff,k); R=rod(p[:3]); C=-R.T@p[3:6]
        print("free f",ff,"k1",k,"rms px %.2f"%np.sqrt((e**2).mean()),"f %.0f k1 %.4f"%(p[6],p[7]),"camera at",np.round(C,3))
    p,e=fit(P,True,False)
    for r,x in zip(P,e): print(r[:4],np.round(x,1))
