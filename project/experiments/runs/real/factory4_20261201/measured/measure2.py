import json
from solve3 import *
from lines2 import plan
tr=dict(np.load("traces.npz")); tr["newC1"]=tr["newC1"][tr["newC1"][:,0]<1797]; tr["newC2"]=tr["newC2"][tr["newC2"][:,0]<1811]; tr["oldC1"]=tr["oldC1"][(tr["oldC1"][:,0]>1290)&(tr["oldC1"][:,0]<1898)]; tr["oldC2"]=tr["oldC2"][(tr["oldC2"][:,0]>1306)&(tr["oldC2"][:,0]<1887)]
def rigid(a,b):
    ca,cb=a.mean(0),b.mean(0); U_,_,Vt=np.linalg.svd((a-ca).T@(b-cb)); R=(U_@Vt).T
    if np.linalg.det(R)<0: Vt[-1]*=-1; R=(U_@Vt).T
    return R,cb-R@ca
GOOD=[r for r in P if r[3]==0 and r[0]!="RACK" and r[:4] not in BAD]
def measure(cam,SC=.99,drop=()):
    g=lambda p:ray(cam,np.asarray(p,float))*SC
    use=[r for r in GOOD if r[0] not in drop]; s=g([r[4:6] for r in use]); d=np.array([r[1:3] for r in use]); R,t=rigid(s,d); toM=lambda X:X@R.T+t
    e=g(np.load("edge_left.npy")[:,[1,0]]); e=e[(e[:,0]>.0)]; c=np.polyfit(e[:,0],e[:,1],1); th=np.arctan(c[0]); Rp=np.array([[np.cos(th),np.sin(th)],[-np.sin(th),np.cos(th)]]); e0=(e@Rp.T)[:,1].mean()
    toP=lambda X:X@Rp.T-np.array([0,e0])
    o={}
    for k,p in tr.items():
        n=k[3:]; P0,P1=map(np.array,plan[n]); L=np.linalg.norm(P1-P0); u=(P1-P0)/L; nn=np.array([-u[1],u[0]]); X=toM(g(p)); al,la=(X-P0)@u,(X-P0)@nn; q=np.argsort(al); al,la=al[q],la[q]
        f=np.polyfit(al,la,1); dev=la-np.polyval(f,al); sm=np.array([np.median(dev[np.abs(al-a)<.004]) for a in al]); mm=lambda v:float(v*1e3)
        r=dict(start=mm(np.hypot(al[:8].mean(),la[:8].mean())),end=mm(np.hypot(al[-8:].mean()-L,la[-8:].mean())),start_al=mm(al[0]),end_al=mm(al[-1]-L),start_la=mm(la[:8].mean()),end_la=mm(la[-8:].mean()),mean_la=mm(np.polyval(f,L/2)),angle=float(np.degrees(np.arctan(f[0]))),straight=mm(np.abs(sm).max()),maxla=mm(np.abs(la).max()),ink=float(len(np.unique(np.round(al/.001)))/((L)/.001)))
        Y=toP(g(p)); fp=np.polyfit(Y[:,0],Y[:,1],1) if n[0]=="W" else np.polyfit(Y[:,1],Y[:,0],1)
        r["paper_angle"]=float(np.degrees(np.arctan(fp[0]))); r["paper_y"]=mm(Y[:,1].mean()-P0[1]) if n[0]=="W" else None
        r["profile"]=[[float(b*20),mm(np.median(dev[np.abs(al*1e3-b*20)<10]))] for b in range(int(L*50)+1) if (np.abs(al*1e3-b*20)<10).sum()>8]
        o[k]=r
        if n[0]=="W": o[k]["_x"]=(al,la)
    for s_ in ("new","old"):
        g1,g2=o[s_+"W1"],o[s_+"W2"]; o[s_+"_spacing"]=[float(120+g2["mean_la"]-g1["mean_la"])]; o[s_+"_parW"]=float(g2["angle"]-g1["angle"]); o[s_+"_parC"]=float(o[s_+"C2"]["angle"]-o[s_+"C1"]["angle"]); o[s_+"_CtoW1"]=[float(90+o[s_+"W1"]["angle"]-o[s_+c]["angle"]) for c in("C1","C2")]; o[s_+"_Cspacing"]=float(120+o[s_+"C2"]["mean_la"]-o[s_+"C1"]["mean_la"]) if False else float(120+(o[s_+"C1"]["mean_la"]*-1+o[s_+"C2"]["mean_la"]*1))
    Rb=toM(g([r[4:6] for r in P if r[0]=="RACK" and r[3]==0])); o["rack_dev"]=((Rb-np.array([r[1:3] for r in P if r[0]=="RACK" and r[3]==0]))*1e3).tolist()
    o["frame_resid"]=((s@R.T+t-d)*1e3).round(1).tolist(); o["paper_vs_machines_deg"]=float(np.degrees(np.arctan2(R[1,0],R[0,0])-np.arctan2(Rp[1,0],Rp[0,0])))
    bb=toP(s); o["machine_front_y_paper_mm"]=[round(float(y*1e3-764),1) for (x,y),r in zip(bb,use) if r[2]==.764]
    return o
V={}
for k,kw in VAR.items():
    if k=="no tape" or k=="no RACK": continue
    cam=solve(**kw)[0][:8]; V[k]=measure(cam)
    if k=="base":
        for sc in (.983,.997): V["scale %.3f"%sc]=measure(cam,sc)
        for m in ("M1","M2","M3"): V["frame without "+m]=measure(cam,.99,(m,))
B0=V["base"]
for k in [s+n for s in("new","old") for n in("W1","C2","C1","W2")]:
    f=lambda q:"%.1f [%.1f, %.1f]"%(B0[k][q],min(v[k][q] for v in V.values()),max(v[k][q] for v in V.values())); g2=lambda q:"%.2f [%.2f, %.2f]"%(B0[k][q],min(v[k][q] for v in V.values()),max(v[k][q] for v in V.values()))
    print(k,"start",f("start"),"end",f("end"),"| al",f("start_al"),f("end_al"),"| la start",f("start_la"),"mid",f("mean_la"),"end",f("end_la"),"| angle",g2("angle"),"| straight",f("straight"),"| ink %.2f"%B0[k]["ink"],"| maxlat",f("maxla"),"| paper y",B0[k]["paper_y"],"paper ang %.2f"%B0[k]["paper_angle"])
for q in ("new_spacing","new_parW","new_parC","new_CtoW1","new_Cspacing","old_spacing","old_parW","old_parC","old_CtoW1","old_Cspacing","rack_dev","frame_resid","paper_vs_machines_deg","machine_front_y_paper_mm"):
    print(q,np.round(B0[q],2).tolist())
for k in V: 
    for n in list(V[k]):
        if isinstance(V[k][n],dict): V[k][n].pop("_x",None)
json.dump(V,open("line_results.json","w"),indent=1)
