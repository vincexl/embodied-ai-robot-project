"""AC-1..AC-3 (docs/REQUIREMENTS.md section 4) for the photo-traced lines, with sensitivity. Claude, 2026-11-30."""
import subprocess, sys, json, numpy as np
if len(sys.argv)<2:
    src=open("lines.py",encoding="utf-8").read().replace("result_{SC}.json","tmp_{SC}.json").replace('np.save(f"pts_{n}.npy",pts)','np.save(f"work/pts_{n}.npy",pts)').replace('np.load("','np.load("work/')
    tail='''
E={}
for n in seed:
    p=np.load(f"work/pts_{n}.npy"); P0,P1=map(np.array,plan[n]); pd=(P1-P0)/np.linalg.norm(P1-P0); pn=np.array([-pd[1],pd[0]]); r={}
    for f,T in (("boxes",toM),("paper",toS)):
        X=T(p); al=(X-P0)@pd; o=np.argsort(al); a0=np.median(X[o[:8]],0)-np.array(pd)*(np.median(al[o[:8]])-al[o[0]]); a1=np.median(X[o[-8:]],0)+np.array(pd)*(al[o[-1]]-np.median(al[o[-8:]]))
        r[f]=[float(np.linalg.norm(a0-P0)*1e3),float(np.linalg.norm(a1-P1)*1e3)]
    r["angle"]=out[n]["angle_boxes_deg"]; r["angle_paper"]=out[n]["angle_sheet_deg"]; r["straight"]=out[n]["straight_max_mm"]; r["ink"]=out[n]["ink_share"]
    c=p.mean(0); d=np.array(out[n]["_dir"]); t=(p-c)@d; e=(p-c)@np.array([-d[1],d[0]]); b=np.round((t-t.min())/.02).astype(int)
    off=((T:=toM)(p)[:,0].min() if n[0]=="W" else 0)
    r["profile"]=[[float((b0*.02+off)*1e3) if n[0]=="W" else float(b0*20), float(np.median(e[b==b0])*1e3)] for b0 in np.unique(b) if (b==b0).sum()>=4]; E[n]=r
json.dump(E,open("work/E.json","w"))
'''
    def go(sc,k1="True",drop=None):
        s=(src+tail).replace("solve(k1=True)",f"solve(k1={k1})")
        if drop: s=s.replace('if r[0]!="RACK"]',f'if r[0] not in ("RACK","{drop}")]')
        open("work/ac_run.py","w").write(s); subprocess.run([sys.executable,"work/ac_run.py",str(sc),"q"],check=True); return json.load(open("work/E.json"))
    V={"base":go(.99),"scale-":go(.983),"scale+":go(.997),"noK1":go(.99,"False"),"-M1":go(.99,"True","M1"),"-M2":go(.99,"True","M2"),"-M3":go(.99,"True","M3")}
    for n in V["base"]:
        f=lambda k:(min(abs(v[n][k]) for v in V.values()),max(abs(v[n][k]) for v in V.values()))
        e=lambda fr:[(round(V["base"][n][fr][i],1),round(min(v[n][fr][i] for v in V.values()),1),round(max(v[n][fr][i] for v in V.values()),1)) for i in (0,1)]
        print(n,"ends vs boxes (value,min,max)",e("boxes"),"| vs paper",e("paper"),"| angle",[round(x,2) for x in f("angle")],"paper",round(V["base"][n]["angle_paper"],2),"| straight",[round(x,2) for x in f("straight")])
    json.dump(V,open("ac_results.json","w"))
