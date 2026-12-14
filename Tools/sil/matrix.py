import json,os,sys
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from sim import Sil,build_track,base_cfg
H=os.path.dirname(os.path.abspath(__file__))
new=Sil(os.path.join(H,'libtrack.dll')); old=Sil(os.path.join(H,'libtrack_lead085.dll'))
def cfg_new(): 
    c=base_cfg(); c.update(lookahead=165,ay=1.45,decel=6.5,accel=1.5,use_far=True); return c
def cfg_old():
    c=base_cfg(); c.update(lookahead=160,ay=1.8,decel=4.5,use_far=True); return c
rows=[]
def add(tag,lib,c,track,**kw):
    r=lib.run(c,track,**kw); rows.append(dict(tag=tag,**r))
for rs in (0.85,1.0,1.15):
    tr=build_track(rs)
    add(f'new_r{rs}',new,cfg_new(),tr)
    add(f'old_r{rs}',old,cfg_old(),tr)
tr=build_track()
for lat in (-0.05,0.05):
    add(f'new_lat{lat}',new,cfg_new(),tr,start_lat=lat)
for yaw in (-0.05,0.05):
    add(f'new_yaw{yaw}',new,cfg_new(),tr,start_yaw=yaw)
for d in (30,40,60):
    add(f'new_delay{d}',new,cfg_new(),tr,delay_ms=d)
for hz in (30,50):
    add(f'new_hz{hz}',new,cfg_new(),tr,vision_hz=hz)
for g in (1.6,1.8,2.0):
    c=cfg_new(); c['grip']=g; add(f'new_grip{g}',new,c,tr)
json.dump(rows,open(os.path.join(H,'matrix.json'),'w',encoding='utf-8'))
for r in rows: print(json.dumps(r,ensure_ascii=False))
