"""Metric frame of the paper from the photo, with no use of where the boxes or lines should be. Claude, 2026-11-30.
Scale: the cm marks of the tape measure on the floor, and the box sizes. Axes: the paper's two long edges (parallel)."""
import numpy as np, sys
sys.path.insert(0,"."); from campose import P,proj,ray,rod,fit
T=np.load("tape.npy")[::4]
L=np.array([(777,720),(787,1320),(800.5,2025),(805.5,2720),(812,3420)],float)
RT=np.array([(2079.5,1020),(2100,1620),(2116,2020),(2134.5,2370),(2160,2822),(2184,3320)],float)
PEN=np.array([(2080,1620),(2095,2020),(2115,2370),(2138,2822),(2163,3320)],float)
BOT=np.array([(865,3671),(1425,3623),(2125,3568)],float); TIU=np.array([(865,3482),(1425,3436),(2125,3380)],float); TIL=np.array([(865,3512),(1425,3465),(2125,3407)],float)
TOPE=np.array([(1125,535),(1425,545),(1825,560)],float); TOPI=np.array([(825,546),(1125,557),(1425,568),(1825,582)],float)
names=["M1","M2","M3","RACK"]; B={"M1":(.14,.815),"M2":(.58,.815),"M3":(1.42,.815),"RACK":(1.86,.12)}
def solve(use_tape=True,use_box=True,fprior=60.,k1=False,boxscale=False,sb=2.0):
    p0,_=fit(P,True,False); n=8+12+3+1+1
    q=np.r_[p0,np.zeros(12),[0.22,-.05,0.],[.9],[1.]]
    X0=np.array([r[1:4] for r in P],float);U=np.array([r[4:6] for r in P],float);idx=np.array([names.index(r[0]) for r in P]);c=np.array([B[r[0]] for r in P])
    free=list(range(0,7))+([7] if k1 else [])+(list(range(8,20)) if use_box else [])+([20,21,22] if use_tape else [])+[23]+([24] if boxscale else [])
    def res(q):
        o=q[8:20].reshape(4,3)[idx]; d=(X0[:,:2]-c)*q[24]; ca,sa=np.cos(o[:,2]),np.sin(o[:,2]); X=X0.copy(); X[:,2]*=q[24]
        X[:,0]=c[:,0]+ca*d[:,0]-sa*d[:,1]+o[:,0]; X[:,1]=c[:,1]+sa*d[:,0]+ca*d[:,1]+o[:,1]
        r=[]
        if use_box: r.append(((proj(q[:8],X)-U)/sb).ravel())
        if use_tape:
            d=T[:,2]*.01; Z=np.c_[q[20]+d*np.cos(q[22]),q[21]+d*np.sin(q[22]),0*d]; r.append(((proj(q[:8],Z)-T[:,[1,0]])/1.2).ravel())
        r.append(ray(q[:8],L)[:,1]/.001); r.append((ray(q[:8],RT)[:,1]-q[23])/.001)
        r.append([(q[6]-2795)/fprior]); 
        # gauge: x origin by the mean box shift in x; y and turn are fixed by the left edge
        r.append([ray(q[:8],TOPE)[:,0].mean()/1e-4])
        return np.concatenate([np.atleast_1d(v).ravel() for v in r])
    for _ in range(200):
        e=res(q);J=np.array([(res(q+h*np.eye(25)[i])-e)/h for i in free for h in [1e-6 if i!=6 else 1e-2]]).T
        w=1/np.sqrt(1+(e/3)**2);d=np.linalg.lstsq(J*w[:,None],-e*w,rcond=None)[0];s=min(1,.2/np.abs(d).max()) if np.abs(d[:6]).max()>.2 else 1;q[free]+=d*s
        if np.abs(d).max()<1e-9:break
    return q,res(q)
if __name__=="__main__":
    for kw in ({},{"k1":True},{"use_box":False},{"use_tape":False},{"boxscale":True},{"fprior":1e6},{"k1":True,"boxscale":True}):
        q,e=solve(**kw);p=q[:8];R=rod(p[:3]);g=lambda a:ray(p,a)
        print(kw,"f %.0f k1 %.4f cam"%(p[6],p[7]),np.round(-R.T@p[3:6],2),"chi/n %.2f"%np.sqrt((e**2).mean()),"box scale %.4f"%q[24])
        print("   paper width %.1f mm | pencil y %.1f ±%.1f | left edge resid %s | right %s"%(q[23]*1000,g(PEN)[:,1].mean()*1000,g(PEN)[:,1].std()*1000,np.round(g(L)[:,1]*1000,1),np.round((g(RT)[:,1]-q[23])*1000,1)))
        print("   x: top edge",np.round(g(TOPE)[:,0]*1000,0),"top tape inner",np.round(g(TOPI)[:,0]*1000,0),"tape@2m upper",np.round(g(TIU)[:,0]*1000,0),"lower",np.round(g(TIL)[:,0]*1000,0),"paper end",np.round(g(BOT)[:,0]*1000,0))
        for r in P:
            if r[3]==0: print("   ",r[0],r[1:3],np.round(g(np.array([r[4:6]]))[0]*1000-np.array(r[1:3])*1000,0),end="")
        ln=g(np.array([(1369,1290),(1422,3145),(1539,1188),(1595,3129),(996,1870),(1387,1866),(1008,2045),(1380,2039)],float))*1000
        print("\n    W1",np.round(ln[0],0),np.round(ln[1],0),"W2",np.round(ln[2],0),np.round(ln[3],0),"C1",np.round(ln[4],0),np.round(ln[5],0),"C2",np.round(ln[6],0),np.round(ln[7],0))
