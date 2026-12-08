"""Bundle 2: near-face base corners, tape, left paper edge line, pencil line on the right; box height free. Claude, 2026-12-01."""
from cam2 import *
import cam2
Tn=[(2,981.7,820),(10,1161.7,821),(15,1273.3,821),(20,1388.3,821),(91,3020,822),(95,3113.3,822),(101,3253.3,822),(105,3346.7,822),(110,3465,822),(112,3509.3,822)]
T=np.array([(x,y,c*.01) for c,y,x in Tn]); names=["M1","M2","M3","RACK"]; B={"M1":(.14,.815),"M2":(.58,.815),"M3":(1.42,.815),"RACK":(1.86,.12)}
BAD={("M3",1.3535,.866,0),("M1",.0735,.764,0),("M2",.5135,.764,0)}
EL=np.load("edge_left.npy")[::2]
def solve(k1=False,h=True,tape=True,drop=(),tops=True,f0=4455.,sf=150.,sb=1.5,edge=False,droppt=()):
    rows=[r for r in P if r[:4] not in BAD and r[0] not in drop and (tops or r[3]==0) and r[:4] not in droppt]
    X0=np.array([r[1:4] for r in rows],float);U=np.array([r[4:6] for r in rows],float);idx=np.array([names.index(r[0]) for r in rows]);ce=np.array([B[r[0]] for r in rows]); nt=len(rows)
    def bp(o4,hs):
        o=o4[idx]; d=X0[:,:2]-ce; ca,sa=np.cos(o[:,2]),np.sin(o[:,2]); X=X0.copy(); X[:,2]*=hs
        X[:,0]=ce[:,0]+ca*d[:,0]-sa*d[:,1]+o[:,0]; X[:,1]=ce[:,1]+sa*d[:,0]+ca*d[:,1]+o[:,1]; return X
    q=np.zeros(26); q[6]=f0; R0=np.array([[0,1,0],[1,0,0],[0,0,-1.]]); q[:3]=np.pi*np.array([1,1,0])/np.sqrt(2); q[3:6]=-R0@np.array([1.,.45,0])+[0,0,1.95]; q[20:23]=[.15,-.06,0]; q[23]=1.
    use=[names.index(n) for n in names if n not in drop]; mach=[i for i in use if i<3]
    free=list(range(6))+[6]+([7] if k1 else [])+[8+3*i+j for i in use for j in range(3)]+([20,21,22] if tape else [])+([23] if h and tops else [])+([24,25] if edge else [])
    def res(q):
        o=q[8:20].reshape(4,3); r=[((proj(q[:8],bp(o,q[23]))-U)/sb).ravel()]
        if tape: d=T[:,2]; Z=np.c_[q[20]+d*np.cos(q[22]),q[21]+d*np.sin(q[22]),0*d]; e=proj(q[:8],Z)-T[:,:2]; r+=[e[:,1]/1.,e[:,0]/3.]
        m=o[mach]; r.append([m[:,0].mean()/1e-5,m[:,1].mean()/1e-5,(m[-1,1]-m[0,1])/1e-5,(q[6]-f0)/sf])
        for i in use: r.append([o[i,2]/np.radians(3.)])
        if edge: Y=ray(q[:8],EL[:,[1,0]]); r.append((Y[:,1]-q[24]-q[25]*Y[:,0])/.0015)
        return np.concatenate([np.ravel(v) for v in r])
    for stage in (0,1):
        fr=[i for i in free if i<6] if stage==0 else free; lam=1e-3
        c=(lambda v:np.sum(np.sqrt(1+(v/3)**2))) if stage else (lambda v:(v**2).sum())
        for _ in range(500):
            e=res(q); J=np.array([(res(q+hh*np.eye(26)[i])-e)/hh for i in fr for hh in [1e-6 if i!=6 else 1e-2]]).T; w=1/np.sqrt(1+(e/3)**2) if stage else np.ones(len(e))
            A=J*w[:,None]; M=A.T@A; d=np.linalg.solve(M+lam*np.diag(np.diag(M)+1e-12),-A.T@(e*w)); q2=q.copy(); q2[fr]+=d; e2=res(q2)
            if c(e2)<c(e): q=q2; lam/=3
            else: lam*=4
            if np.abs(d).max()<1e-10 or lam>1e14: break
    e=res(q); return q,np.sqrt(np.median((e[:2*nt]*sb)**2)/.455),np.sqrt((e[2*nt:2*nt+len(T)]**2).mean()) if tape else np.nan,rows,(e[:2*nt]*sb).reshape(-1,2)
VAR={"base":{}, "k1":dict(k1=True),"f tight":dict(sf=20.),"f free":dict(sf=1e6),"no tape":dict(tape=False),"edge":dict(edge=True),"edge+k1":dict(edge=True,k1=True),"base corners only":dict(tops=False,sf=40.),"no RACK":dict(drop=("RACK",),sf=60.),"no M1":dict(drop=("M1",)),"no M2":dict(drop=("M2",)),"no M3":dict(drop=("M3",))}
if __name__=="__main__":
    for k,kw in VAR.items():
        q,s,t,rows,rr=solve(**kw); R=rod(q[:3]); print("%-18s f %.0f k1 %.4f cam %s box px(rob) %.2f tape px %.2f height x%.3f"%(k,q[6],q[7],np.round(-R.T@q[3:6],3),s,t,q[23]), {n:(np.round(o[:2]*1e3,1).tolist(),round(float(np.degrees(o[2])),2)) for n,o in zip(names,q[8:20].reshape(4,3)) if n not in kw.get("drop",())})
        if k=="base":
            for r,x in zip(rows,rr): print("    ",r[:4],np.round(x,1))
