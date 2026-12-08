import sys; sys.argv=["x"]
exec(open("measure2.py").read().split("V={}")[0])
cam=solve()[0][:8]; g=lambda p:ray(cam,np.asarray(p,float))*.99
# 1 ink gaps along each W line (machine frame), raw presence from the trace points
s=g([r[4:6] for r in GOOD]); d=np.array([r[1:3] for r in GOOD]); R,t=rigid(s,d)
for n in ("newW1","newW2","newC1","newC2","oldW1","oldW2"):
    X=g(tr[n])@R.T+t; P0,P1=map(np.array,plan[n[3:]]); L=np.linalg.norm(P1-P0); al=np.sort((X-P0)@((P1-P0)/L)); dd=np.diff(al); i=np.where(dd>.004)[0]
    print(n,"ink covers %.1f%% of plan;"%(100*(1-dd[i].sum()/L) if 0 else 100*len(np.unique(np.round(al*1e3)))/(L*1e3)),"gaps mm (start pos, length):",[(int(al[j]*1e3),round(float(dd[j]*1e3))) for j in i],"first %.0f last %.0f mm vs plan ends"%(al[0]*1e3,(al[-1]-L)*1e3))
# 2 with the rack in the reference
G4=[r for r in P if r[3]==0 and r[:4] not in BAD]; s4=g([r[4:6] for r in G4]); d4=np.array([r[1:3] for r in G4]); R4,t4=rigid(s4,d4); print("4 box frame residual mm",((s4@R4.T+t4-d4)*1e3).round(1).tolist())
for n in ("W1","C2","C1","W2"):
    X=g(tr["new"+n])@R4.T+t4; P0,P1=map(np.array,plan[n]); L=np.linalg.norm(P1-P0);u=(P1-P0)/L;nn=np.array([-u[1],u[0]]); al=(X-P0)@u; la=(X-P0)@nn; q=np.argsort(al); f=np.polyfit(al,la,1)
    print("  with rack",n,"start %.1f end %.1f angle %.2f"%(np.hypot(al[q[:8]].mean(),la[q[:8]].mean())*1e3,np.hypot(al[q[-8:]].mean()-L,la[q[-8:]].mean())*1e3,np.degrees(np.arctan(f[0]))))
# 3 straightness profiles (20 mm bins) of new and old W lines, the left paper edge and the pencil line on the right
def prof(X,u0):
    c=np.polyfit(X[:,0],X[:,1],1); e=(X[:,1]-np.polyval(c,X[:,0]))*1e3; b=np.arange(.46,1.81,.05); return np.array([np.median(e[(X[:,0]>=q)&(X[:,0]<q+.05)]) if ((X[:,0]>=q)&(X[:,0]<q+.05)).sum()>2 else np.nan for q in b])
img=np.load("work/img2.npy"); gr=img.mean(2)
e=np.load("edge_left.npy"); RES={"left edge":prof(g(e[:,[1,0]])@R.T+t,0)}
pk=[]
for r in range(1900,4600):
    xc=np.interp(r,[2300,2800],[2981,2992]); xs=np.arange(xc-7,xc+7.01,.25); v=np.mean([np.interp(xs,np.arange(gr.shape[1]),gr[k]) for k in range(r-5,r+6)],0); b=np.polyval(np.polyfit(xs,v,2),xs); w=np.clip(b-v,0,None); j=w.argmax(); m=slice(max(0,j-5),j+6)
    if w.max()>2.5 and 2<j<len(xs)-3: pk.append(((w[m]*xs[m]).sum()/w[m].sum(),r))
pk=np.array(pk); c=np.polyfit(pk[:,1],pk[:,0],2); k=np.abs(pk[:,0]-np.polyval(c,pk[:,1]))<2.5; pk=pk[k]; RES["pencil line"]=prof(g(pk)@R.T+t,0)
for n in("newW1","newW2","oldW1","oldW2"): RES[n]=prof(g(tr[n])@R.T+t,0)
for k,v in RES.items(): print("%-11s"%k," ".join("%5.1f"%x if x==x else "   . " for x in v),"| max %.1f"%np.nanmax(np.abs(v)))
def cor(a,b): k=~(np.isnan(a)|np.isnan(b)); return np.corrcoef(a[k],b[k])[0,1]
K=list(RES)
for i in range(len(K)):
    for j in range(i+1,len(K)): print(K[i],"~",K[j],"r=%.2f"%cor(RES[K[i]],RES[K[j]]),end="; ")
print()
