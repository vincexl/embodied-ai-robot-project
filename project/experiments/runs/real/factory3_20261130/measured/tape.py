import numpy as np
from PIL import Image
im=np.asarray(Image.open("work/sheet_up.png").convert("RGB"),float)
yel=(im[...,0]+im[...,1])/2-im[...,2]          # yellow-ness
rows=np.arange(915,2545); cen=[]; x=688.
for r in rows:
    w=np.arange(int(x)-14,int(x)+15); v=np.clip(yel[r-2:r+3][:,w].mean(0)-25,0,None)
    if v.sum()>80: x=.9*x+.1*(v*w).sum()/v.sum()
    cen.append(x)
cen=np.array(cen)
g=im.mean(2); prof=np.array([g[r,int(round(c))-4:int(round(c))+5].mean() for r,c in zip(rows,cen)])
k=41; base=np.convolve(np.pad(prof,k//2,mode="edge"),np.ones(k)/k,"valid"); s=np.convolve(prof-base,np.hanning(7)/3.,"same")
# phase tracking: local frequency by windowed correlation with a complex exponential
def local(c,f0,h=45):
    i=np.arange(max(0,c-h),min(len(s),c+h)); w=np.hanning(len(i)); best=None
    for P in np.arange(f0*.93,f0*1.07,.02):
        z=(s[i]*w*np.exp(-2j*np.pi*(i-c)/P)).sum(); 
        if best is None or abs(z)>best[0]: best=(abs(z),P,np.angle(z))
    return best
out=[];P=14.0;tot=0;prev=None
for c in range(40,len(s)-40,15):
    a,P2,ph=local(c,P)
    if prev is not None:
        pc,pP,pph=prev; adv=(c-pc)/((pP+P2)/2); want=pph/(2*np.pi)+adv; d=(ph/(2*np.pi)-want+.5)%1-.5; tot+=adv+d
        jump=d
    else: jump=0
    out.append((rows[c],cen[c],tot,P2,a,jump)); prev=(c,P2,ph); P=.8*P+.2*P2
o=np.array(out); np.save("tape.npy",o)
for t in o[::8]: print("row %d x %.1f cm %.2f period %.2f strength %.0f jump %.2f"%tuple(t))
print("total cm",o[-1,2],"over rows",o[0,0],o[-1,0])
