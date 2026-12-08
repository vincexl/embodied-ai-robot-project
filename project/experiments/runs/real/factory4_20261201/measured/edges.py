import numpy as np
from PIL import Image
a=np.asarray(Image.open("sheet.png").convert("RGB"),float); g=a.mean(2); np.save("work/img2.npy",a.astype(np.float32))
# left paper edge (y=0): dark floor/tape -> white paper, sub-pixel maximum gradient, every 100 rows
def edge(x0,r0,x1,r1,half=22):
    out=[]
    for r in range(r0,r1,40):
        xc=np.interp(r,[r0,r1],[x0,x1]); xs=np.arange(xc-half,xc+half); v=np.mean([np.interp(xs,np.arange(g.shape[1]),g[q]) for q in range(r-6,r+7)],0); d=np.gradient(np.convolve(v,np.ones(3)/3,"same"))[3:-3]; j=np.argmax(np.abs(d)); m=slice(max(0,j-3),j+4); w=np.abs(d[m]); out.append((r,(w*xs[3:-3][m]).sum()/w.sum(),d[j]))
    return np.array(out)
for nm,args in (("left",(966,650,974,4950)),):
    e=edge(*args); c=np.polyfit(e[:,0],e[:,1],1); k=np.abs(e[:,1]-np.polyval(c,e[:,0])); print(nm,len(e),"median resid",np.median(k)); print(np.round(e[::8],1)); np.save("edge_left.npy",e)
