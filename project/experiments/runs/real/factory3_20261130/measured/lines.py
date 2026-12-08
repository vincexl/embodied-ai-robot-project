"""Measure the four drawn lines on the photo of take factory3_20261130. Claude, 2026-11-30."""
import numpy as np, json, sys
sys.path.insert(0,"."); from bundle import *
from PIL import Image
SC=float(sys.argv[1]) if len(sys.argv)>1 else .99
quiet=len(sys.argv)>2
q,_=solve(k1=True); cam=q[:8]
g=lambda a:ray(cam,np.atleast_2d(np.asarray(a,float)))*SC          # px -> m, paper axes
inv=lambda X:proj(cam,np.c_[np.atleast_2d(X)/SC,np.zeros(len(np.atleast_2d(X)))])
mk=json.load(open("marks.json"))["corners"]; C={k:g(v)[0] for k,v in mk.items()}
def rigid(a,b):
    ca,cb=a.mean(0),b.mean(0); U,_,Vt=np.linalg.svd((a-ca).T@(b-cb)); R=(U@Vt).T
    if np.linalg.det(R)<0: Vt[-1]*=-1; R=(U@Vt).T
    return R,cb-R@ca
# frame 1: the three machine boxes, which are what the lidar matched; frame 2: the paper corners the user marked
base=[r for r in P if r[3]==0]; mb=[r for r in base if r[0]!="RACK"]
src=np.array([g(r[4:6])[0] for r in mb]); dst=np.array([r[1:3] for r in mb]); Rm,tm=rigid(src,dst); rm=src@Rm.T+tm-dst
ex=(C["D"]-C["A"]);ex/=np.linalg.norm(ex); Rs=np.array([ex,[-ex[1],ex[0]]]); ts=-Rs@C["A"]
toM=lambda X:np.atleast_2d(X)@Rm.T+tm; toS=lambda X:np.atleast_2d(X)@Rs.T+ts
a=np.asarray(Image.open("work/sheet_up.png").convert("RGB"),float); red=a[...,0]-(a[...,1]+a[...,2])/2
def samp(px):
    x,y=px[:,0],px[:,1]; i,j=np.floor(x).astype(int),np.floor(y).astype(int); u,v=x-i,y-j
    return red[j,i]*(1-u)*(1-v)+red[j,i+1]*u*(1-v)+red[j+1,i]*(1-u)*v+red[j+1,i+1]*u*v
seed={"W1":((1369,1290),(1422,3145)),"W2":((1539,1188),(1595,3129)),"C1":((1387,1866),(996,1870)),"C2":((1380,2039),(1008,2045))}
plan={"W1":((.46,.36),(1.8,.36)),"W2":((.46,.48),(1.8,.48)),"C1":((.94,.36),(.94,.10)),"C2":((1.06,.36),(1.06,.10))}
def trace(n):
    p0,p1=g(seed[n][0])[0],g(seed[n][1])[0]; d=p1-p0;L=np.linalg.norm(d);d/=L;nn=np.array([-d[1],d[0]])
    pre=.11 if n=="W1" else .05
    s=np.arange(-pre,L+.05,.001); o=np.arange(-.014,.01401,.00025); G=p0+s[:,None,None]*d+o[None,:,None]*nn
    v=samp(inv(G.reshape(-1,2))).reshape(len(s),len(o)); k=np.hanning(9);k/=k.sum(); v=np.apply_along_axis(lambda c:np.convolve(c,k,"same"),0,v)
    w=v-np.median(v,1,keepdims=True); sd=np.median(np.abs(w))*1.48
    # best path along the line (dynamic programming, at most 0.25 mm sideways per mm), then keep stations with ink on it
    cost=-np.clip(w,0,6*sd+20); D=cost.copy(); bk=np.zeros(D.shape,int)
    for i in range(1,len(s)):
        c=np.stack([np.r_[np.inf,D[i-1,:-1]],D[i-1],np.r_[D[i-1,1:],np.inf]]); m=c.argmin(0); D[i]+=c.min(0); bk[i]=m-1
    j=D[-1].argmin(); path=[j]
    for i in range(len(s)-1,0,-1): j=min(len(o)-1,max(0,j+bk[i,j])); path.append(j)
    path=np.array(path[::-1]); nz=max(1.3,np.median(np.abs(w[:,np.r_[:10,-10:0]])-0)*1.48)
    pts=[];S=[]
    for i,j in enumerate(path):
        m=slice(max(0,j-4),j+5); h=w[i][m].max()
        if not h>4.5*nz: continue
        ww=np.clip(w[i][m]-.3*h,0,None); pts.append(p0+s[i]*d+(ww*o[m]).sum()/ww.sum()*nn); S.append(s[i])
    pts=np.array(pts);S=np.array(S); run=np.split(np.arange(len(S)),np.where(np.diff(S)>.0025)[0]+1); keep=np.concatenate([r for r in run if len(r)>=4]); pts,S=pts[keep],S[keep]
    for _ in range(3):
        c=np.polyfit(S,(pts-p0)@nn,1); e=(pts-p0)@nn-np.polyval(c,S); k=np.abs(e)<.009; pts,S=pts[k],S[k]
    return pts
out={}
for n in seed:
    pts=trace(n); r={}
    c=pts.mean(0);d=np.linalg.svd(pts-c,full_matrices=False)[2][0]; d*=np.sign((pts[-1]-pts[0])@d); nn=np.array([-d[1],d[0]]); t=(pts-c)@d; e=(pts-c)@nn
    sm=np.array([np.median(e[np.abs(t-x)<.004]) for x in t])
    r["straight_max_mm"]=np.abs(sm).max()*1e3; r["straight_rms_mm"]=np.sqrt((sm**2).mean())*1e3; r["length_mm"]=(t.max()-t.min())*1e3
    ink=len(np.unique(np.round(t/.001)))*1.; r["ink_share"]=ink/(t.max()-t.min())/1000
    P0,P1=map(np.array,plan[n]); pd=(P1-P0)/np.linalg.norm(P1-P0); pn=np.array([-pd[1],pd[0]])
    for f,T in (("boxes",toM),("sheet",toS)):
        X=T(pts); cc=X.mean(0); dd=np.linalg.svd(X-cc,full_matrices=False)[2][0]; dd*=np.sign(dd@pd)
        r["angle_%s_deg"%f]=float(np.degrees(np.arctan2(dd@pn,dd@pd)))
        lat=(X-P0)@pn; al=(X-P0)@pd; fit=np.polyfit(al,lat,1)
        r["lat_%s_mm"%f]=[float(np.polyval(fit,v)*1e3) for v in (0,np.linalg.norm(P1-P0)/2,np.linalg.norm(P1-P0))]
        r["ends_%s_mm"%f]=[float(np.percentile(al,.2)*1e3),float((np.percentile(al,99.8)-np.linalg.norm(P1-P0))*1e3)]
        r["maxlat_%s_mm"%f]=float(np.abs(lat).max()*1e3)
    r["mid"]=toM(c)[0].tolist(); out[n]=r; np.save(f"pts_{n}.npy",pts)
    out[n]["_dir"]=d.tolist()
A=lambda n:np.degrees(np.arctan2(*out[n]["_dir"][::-1]))
rel={"W1-W2 parallel deg":A("W2")-A("W1"),"C1-C2 parallel deg":A("C2")-A("C1"),"C1 to W1 deg":A("W1")-A("C1"),"C2 to W1 deg":A("W1")-A("C2")}
def gap(a,b,k): return None
X1,X2=np.load("pts_W1.npy"),np.load("pts_W2.npy"); d=np.array(out["W1"]["_dir"]);nn=np.array([-d[1],d[0]])
y2=(X2-X1.mean(0))@nn; rel["W1-W2 spacing mm (start, mid, end)"]=[float(np.polyval(np.polyfit((X2-X1.mean(0))@d,y2,1),v)*1e3) for v in (-.6,0,.6)]
c1,c2=np.load("pts_C1.npy"),np.load("pts_C2.npy"); rel["C1-C2 spacing mm"]=float(((c2.mean(0)-c1.mean(0))@d)*1e3)
setup={"paper AB mm":float(np.linalg.norm(C["B"]-C["A"])*1e3),"CD mm":float(np.linalg.norm(C["C"]-C["D"])*1e3),"AD mm":float(np.linalg.norm(C["D"]-C["A"])*1e3),"BC mm":float(np.linalg.norm(C["C"]-C["B"])*1e3),
 "M boxes resid mm":np.round(rm*1e3,1).tolist(),"boxes in sheet frame minus drawing mm":{f"{r[0]}{r[1:3]}":np.round(toS(g(r[4:6]))[0]*1e3-np.array(r[1:3])*1e3,1).tolist() for r in base},
 "rack in box frame minus drawing mm":[np.round(toM(g(r[4:6]))[0]*1e3-np.array(r[1:3])*1e3,1).tolist() for r in base if r[0]=="RACK"],"angle box frame vs paper deg":float(np.degrees(np.arctan2(Rm[1,0],Rm[0,0])-np.arctan2(Rs[1,0],Rs[0,0]))),
 "control: left edge straight mm":np.round((g(L)@Rs.T+ts)[:,1]*1e3,1).tolist()}
json.dump({"scale":SC,"lines":out,"relations":rel,"setup":setup},open(f"result_{SC}.json","w"),indent=1,default=float)
if not quiet:
    for n,r in out.items(): print(n,{k:(np.round(v,2).tolist() if not isinstance(v,str) else v) for k,v in r.items() if k[0]!="_"})
    print({k:np.round(v,2).tolist() for k,v in rel.items()}); print(json.dumps(setup,indent=0))
