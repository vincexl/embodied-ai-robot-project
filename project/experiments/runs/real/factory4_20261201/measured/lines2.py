"""Trace the 4 new and 4 old lines on IMG_4749 and measure them. Claude, 2026-12-01."""
import json, sys
from solve3 import *
a=np.load("work/img2.npy"); dark=255-a[...,1]; redn=a[...,0]-a[...,1]   # pen: low green
src=dark+1.0*redn
NEW={"W1":((1791,1432),(1834,4487)),"W2":((2061,1449),(2106,4333)),"C1":((1796,2511),(1188,2507)),"C2":((1808,2779),(1204,2779))}
OLD={"W1":((1880,1500),(1917,4480)),"W2":((2150,1453),(2186,4457)),"C1":((1897,2515),(1289,2511.5)),"C2":((1887,2782),(1306,2783))}
plan={"W1":((.46,.36),(1.8,.36)),"W2":((.46,.48),(1.8,.48)),"C1":((.94,.36),(.94,.10)),"C2":((1.06,.36),(1.06,.10))}
def samp(px):
    x,y=px[:,0],px[:,1]; i,j=np.floor(x).astype(int),np.floor(y).astype(int); u,v=x-i,y-j
    return src[j,i]*(1-u)*(1-v)+src[j,i+1]*u*(1-v)+src[j+1,i]*(1-u)*v+src[j+1,i+1]*u*v
def trace(s0,s1,kind="W",hw=.009,branch=0):
    """pixel trace: rectangular strip along the straight seed in pixel space (0.5 px steps across, 1 px along)"""
    p0,p1=np.array(s0,float),np.array(s1,float); d=p1-p0; L=np.linalg.norm(d); d/=L; n=np.array([-d[1],d[0]])
    s=np.arange(-40,L+40,1.); o=np.arange(-20,20.01,.5); G=p0+s[:,None,None]*d+o[None,:,None]*n
    v=samp(G.reshape(-1,2)).reshape(len(s),len(o)); k=np.hanning(7);k/=k.sum(); vs=np.apply_along_axis(lambda c:np.convolve(c,k,"same"),0,v)
    w=vs-np.median(vs,1,keepdims=True); nz=np.median(np.abs(w))*1.48
    cost=-np.clip(w,0,60); D=cost.copy(); bk=np.zeros(D.shape,int)
    for i in range(1,len(s)):
        c=np.stack([np.r_[np.inf,D[i-1,:-1]+2],D[i-1],np.r_[D[i-1,1:]+2,np.inf]]); m=c.argmin(0); D[i]+=c.min(0); bk[i]=m-1
    j=D[-1].argmin(); path=[j]
    for i in range(len(s)-1,0,-1): j=min(len(o)-1,max(0,j+bk[i,j])); path.append(j)
    path=np.array(path[::-1]); px=[];S=[];hh=[]
    for i,j in enumerate(path):
        m=slice(max(0,j-6),j+7); h=w[i][m].max(); hh.append(h)
        if h<max(14,5*nz): continue
        ww=np.clip(w[i][m]-.35*h,0,None); px.append(p0+s[i]*d+(ww*o[m]).sum()/ww.sum()*n); S.append(s[i])
    px=np.array(px);S=np.array(S); run=np.split(np.arange(len(S)),np.where(np.diff(S)>3)[0]+1); keep=np.concatenate([r for r in run if len(r)>=12]); return px[keep]
def envelope(s0,s1,side):
    """two overlapping strokes: follow the outer edge of the dark band on the image-top side; half width from the part where the stroke is alone"""
    p0,p1=np.array(s0,float),np.array(s1,float); d=p1-p0; L=np.linalg.norm(d); d/=L; n=np.array([-d[1],d[0]]); n*=-np.sign(n[1])   # n points to image top
    s=np.arange(-30,L+30,1.); o=np.arange(-14,14.01,.25); v=samp((p0+s[:,None,None]*d+o[None,:,None]*n).reshape(-1,2)).reshape(len(s),len(o)); k=np.hanning(9);k/=k.sum(); v=np.apply_along_axis(lambda c:np.convolve(c,k,"same"),0,v); w=v-np.median(v,1,keepdims=True)
    E=[]
    for i in range(len(s)):
        m=w[i].max()
        if m<25: E.append((np.nan,np.nan)); continue
        ab=np.where(w[i]>.5*m)[0]; E.append((o[ab.max()],o[ab.min()]))
    return p0,d,n,s,np.array(E)
if __name__=="__main__":
    from PIL import Image
    tr={}
    for nm,S in (("new",NEW),("old",OLD)):
        for n in S:
            if n[0]=="W": tr[nm+n]=trace(*S[n])
    # cross lines, new strokes: alone near the far end (y 0.10 to 0.13); top branch in the overlap
    for n in ("C1","C2"):
        for nm,S in (("new",NEW),("old",OLD)):
            p0,d,nn,s,E=envelope(*S[n],1); width=E[:,0]-E[:,1]; L=np.linalg.norm(np.array(S[n][1])-np.array(S[n][0]))
            if nm=="new":
                alone=(s>L-75)&(s<L-12); hw=np.nanmedian(width[alone])/2; c=E[:,0]-hw
            else:
                alone=(s>8)&(s<70); hw=np.nanmedian(width[alone])/2; c=E[:,1]+hw
            ok=~np.isnan(c); px=p0+s[ok,None]*d+c[ok,None]*nn; tr[nm+n]=px; print(nm,n,"stroke width alone %.1f px, band width median %.1f max %.1f"%(2*hw,np.nanmedian(width),np.nanmax(width)),"pts",len(px))
    np.savez("traces.npz",**tr)
    img=Image.fromarray(a.astype(np.uint8)); b=np.asarray(img).copy()
    for k,p in tr.items():
        col=(0,200,0) if k.startswith("new") else (0,90,255)
        for x,y in np.round(p).astype(int): b[y,x]=col
        print(k,"pts",len(p),"first",np.round(p[0]),"last",np.round(p[-1]))
    Image.fromarray(b).save("overlay.png"); Image.fromarray(b).crop((1150,1400,2260,4560)).resize((777,2212)).save("overlay_s.png"); Image.fromarray(b).crop((1150,2440,1960,2840)).resize((1620,800),Image.NEAREST).save("overlay_c.png")
