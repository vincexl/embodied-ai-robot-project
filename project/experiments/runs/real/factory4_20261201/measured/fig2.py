import sys; sys.argv=["x"]
exec(open("measure2.py").read().split("V={}")[0])
from PIL import Image
cam=solve()[0][:8]; g=lambda p:ray(cam,np.asarray(p,float))*.99
s=g([r[4:6] for r in GOOD]); d=np.array([r[1:3] for r in GOOD]); R,t=rigid(s,d)
a=np.load("work/img2.npy"); ppm=1000; xs=np.arange(-.04,2.06,1/ppm); ys=np.arange(.95,-.07,-1/ppm); XX,YY=np.meshgrid(xs,ys); X=np.c_[XX.ravel(),YY.ravel()]; Z=((X-t)@R)/.99; px=proj(cam,np.c_[Z,np.zeros(len(Z))]); x=np.clip(px[:,0],0,a.shape[1]-2); y=np.clip(px[:,1],0,a.shape[0]-2); i=y.astype(int);j=x.astype(int);u=(x-j)[:,None];v=(y-i)[:,None]
im=(a[i,j]*(1-u)*(1-v)+a[i,j+1]*u*(1-v)+a[i+1,j]*(1-u)*v+a[i+1,j+1]*u*v).reshape(len(ys),len(xs),3); im=np.clip(im*1.08,0,255)
Image.fromarray(im.astype(np.uint8)).save("rect.jpg",quality=90); Image.fromarray(im.astype(np.uint8)).resize((1050,510)).save("rect_s.png"); print(im.shape)
# polylines in machine frame and in paper-corner frame (plan coordinates), split at gaps
e=g(np.load("edge_left.npy")[:,[1,0]]); c=np.polyfit(e[:,0],e[:,1],1); th=np.arctan(c[0]); Rp=np.array([[np.cos(th),np.sin(th)],[-np.sin(th),np.cos(th)]]); e0=(e@Rp.T)[:,1].mean(); inn=(g([(966,405)])@Rp.T)[0,0]; toP=lambda p:p@Rp.T-np.array([inn-.0117,e0])
out={"machine":{},"paper":{}}
for k,p in tr.items():
    n=k[3:]; X=g(p)@R.T+t; Y=toP(g(p)); ax=0 if n[0]=="W" else 1; q=np.argsort(X[:,ax]); X,Y=X[q],Y[q]
    cuts=np.where(np.diff(X[:,ax])>.004)[0]+1; 
    for nm,Z in(("machine",X),("paper",Y)):
        seg=[]
        for s_ in np.split(np.arange(len(Z)),cuts):
            if len(s_)<8: continue
            m=Z[s_]; k2=np.ones(9)/9; m=np.c_[[np.convolve(np.pad(m[:,w],4,mode="edge"),k2,"valid") for w in (0,1)]].T; st=max(1,len(m)//max(2,int((m[-1,ax]-m[0,ax])/.006))); m=np.vstack([m[::st],m[-1:]]); seg.append(m.tolist())
        out[nm][k]=seg
out["boxes_paper"]={n:[(toP(g([r[4:6]]))[0]).tolist()+list(r[1:3]) for r in P if r[3]==0 and r[0]==n and r[:4] not in BAD] for n in names}
json.dump(out,open("ink.json","w")); print({n:len(v) for n,v in out["machine"].items()}); print(out["boxes_paper"])
