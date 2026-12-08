"""Control for the straightness result: trace straight things in the same photo with the same camera model. Claude, 2026-11-30."""
import sys; sys.argv=["x",".99","q"]; exec(open("lines.py").read().replace("result_{SC}.json","tmp_{SC}.json").replace('np.save(f"','np.save(f"work/').replace('np.load("','np.load("work/'))
gr=a.mean(2); bl=a[...,2]-a[...,0]
def edge(x0,y0,x1,y1,kind,half=9):
    """sub-pixel column of an edge/line for every image row between two points"""
    P_=[]
    for r in range(int(y0),int(y1)):
        xc=np.interp(r,pts_y,pts_x); X=np.arange(xc-half,xc+half,.25)
        src=gr if kind=="dark" else bl
        rows=[np.interp(X,np.arange(src.shape[1]),src[q]) for q in range(r-4,r+5)]; v=np.mean(rows,0)
        if kind=="dark":
            b=np.polyval(np.polyfit(X,v,1),X); w=np.clip(b-v,0,None); j=w.argmax(); m=slice(max(0,j-5),j+6)
            if w.max()<1.0: continue
            P_.append((( w[m]*X[m]).sum()/w[m].sum(),r))
        else:
            d=np.abs(np.gradient(np.convolve(v,np.ones(5)/5,"same")))[6:-6]; j=d.argmax(); m=slice(max(0,j-6),j+7); P_.append(((d[m]*X[6:-6][m]).sum()/d[m].sum(),r))
    return np.array(P_)
def prof(px):
    p=g(px); X=toM(p); o=np.argsort(X[:,0]); X=X[o]; keep=(X[:,0]>.44)&(X[:,0]<1.82); X=X[keep]
    for _ in range(3):
        c=np.polyfit(X[:,0],X[:,1],1); e=X[:,1]-np.polyval(c,X[:,0]); s=np.median(np.abs(e))*1.48; k=np.abs(e)<3.5*s+.0005; X=X[k]
    c=np.polyfit(X[:,0],X[:,1],1); e=(X[:,1]-np.polyval(c,X[:,0]))*1e3; b=np.arange(.45,1.83,.05); return np.array([np.median(e[(X[:,0]>=q)&(X[:,0]<q+.05)]) if ((X[:,0]>=q)&(X[:,0]<q+.05)).sum()>4 else np.nan for q in b])
R={}
pts_y,pts_x=L[:,1],L[:,0]; R["left paper edge y=0"]=prof(edge(0,1230,0,3180,"edge"))
pts_y,pts_x=PEN[:,1],PEN[:,0]; R["pencil line"]=prof(edge(0,1520,0,3250,"dark",6))
pts_y,pts_x=RT[:,1],RT[:,0]; R["right paper edge"]=prof(edge(0,1520,0,3250,"edge",7))
for n in ("W1","W2"):
    X=toM(np.load(f"work/pts_{n}.npy")); c=np.polyfit(X[:,0],X[:,1],1); e=(X[:,1]-np.polyval(c,X[:,0]))*1e3; b=np.arange(.45,1.83,.05); R[n]=np.array([np.median(e[(X[:,0]>=q)&(X[:,0]<q+.05)]) if ((X[:,0]>=q)&(X[:,0]<q+.05)).sum()>4 else np.nan for q in b])
print("x    "+" ".join("%5.2f"%q for q in np.arange(.475,1.85,.05)))
for k,v in R.items(): print("%-20s"%k+" ".join("%5.1f"%q if q==q else "    ." for q in v))
def cor(a_,b_):
    k=~(np.isnan(a_)|np.isnan(b_)); return np.corrcoef(a_[k],b_[k])[0,1],k.sum()
for a_,b_ in (("W1","W2"),("W1","pencil line"),("W2","pencil line"),("W1","left paper edge y=0"),("W2","left paper edge y=0"),("W1","right paper edge"),("W2","right paper edge"),("pencil line","right paper edge"),("left paper edge y=0","right paper edge")): print(a_,"~",b_,"r=%.2f n=%d"%cor(R[a_],R[b_]))
ref=np.nanmean([R["pencil line"],R["right paper edge"],R["left paper edge y=0"]],0)
d=R["W1"]-R["W2"]; print("rms W1 %.2f W2 %.2f  difference W1-W2 %.2f (max %.2f)"%(np.sqrt(np.nanmean(R["W1"]**2)),np.sqrt(np.nanmean(R["W2"]**2)),np.sqrt(np.nanmean((d-np.nanmean(d))**2)),np.nanmax(np.abs(d-np.nanmean(d)))))
for k in ("pencil line","right paper edge","left paper edge y=0"): print(k,"max |dev| %.1f rms %.2f"%(np.nanmax(np.abs(R[k])),np.sqrt(np.nanmean(R[k]**2))))
