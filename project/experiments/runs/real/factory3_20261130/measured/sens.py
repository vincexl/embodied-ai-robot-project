import subprocess, sys, json, re, numpy as np
src=open("lines.py",encoding="utf-8").read()
def run(sc,k1=True,drop=None):
    s=src.replace("solve(k1=True)",f"solve(k1={k1})")
    if drop: s=s.replace('if r[0]!="RACK"]',f'if r[0] not in ("RACK","{drop}")]')
    s=s.replace('np.save(f"/workspace','(lambda *a:None)(f"/workspace') if False else s
    s=s.replace('open(f"result_{SC}.json","w")','open("work/r.json","w")')
    open("work/l.py","w").write(s); subprocess.run([sys.executable,"work/l.py",str(sc),"q"],check=True); return json.load(open("work/r.json"))
V={"base":run(.99),"scale -0.7%":run(.983),"scale +0.7%":run(.997),"no lens term":run(.99,False),"without M1":run(.99,True,"M1"),"without M2":run(.99,True,"M2"),"without M3":run(.99,True,"M3")}
for k,v in V.items():
    print(k); 
    for n,r in v["lines"].items(): print("  ",n,"straight %.1f/%.1f angle %.2f lat %s ends %s ink %.2f"%(r["straight_max_mm"],r["straight_rms_mm"],r["angle_boxes_deg"],np.round(r["lat_boxes_mm"],1),np.round(r["ends_boxes_mm"],1),r["ink_share"]))
run(.99)
