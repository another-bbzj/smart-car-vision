#!/usr/bin/env python3
import itertools, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import Sil, build_track, base_cfg
HERE=os.path.dirname(os.path.abspath(__file__))
VAR={'fe085':'libtrack_lead085.dll','fe100':'libtrack_lead100.dll'}
track=build_track(); libs={k:Sil(os.path.join(HERE,v)) for k,v in VAR.items()}
rows=[]
for fe,la,ay,dec in itertools.product(VAR,(150,160,170),(1.40,1.50,1.60,1.70),(6.0,6.5,7.0,7.5)):
    cfg=base_cfg(); cfg.update(lookahead=la,ay=ay,decel=dec,accel=1.5,use_far=True)
    r=libs[fe].run(cfg,track); rows.append(dict(fe=fe,la=la,ay=ay,dec=dec,**r))
json.dump(rows,open(os.path.join(HERE,'refine_results.json'),'w',encoding='utf-8'))
ok=[r for r in rows if r['off']==0]
print('feasible',len(ok),'/',len(rows))
for cap in (60,90,120):
    sel=sorted((r for r in ok if r['slip']<=cap and r['max_e']<=0.09),key=lambda r:r['finish'])
    print('--- slip<=%d free=%d'%(cap,len(sel)))
    for r in sel[:6]: print(json.dumps(r,ensure_ascii=False))
front=sorted(ok,key=lambda r:(r['slip'],r['finish']))
print('--- lowest slip ---')
for r in front[:6]: print(json.dumps(r,ensure_ascii=False))
