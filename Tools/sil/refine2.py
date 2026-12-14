import itertools,json,os,sys
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from sim import Sil,build_track,base_cfg
H=os.path.dirname(os.path.abspath(__file__))
V={'base':'libtrack_fe100.dll','noell':'libtrack_noellipse.dll','m080':'libtrack_m080.dll','m100':'libtrack_m100.dll'}
tr=build_track(); libs={k:Sil(os.path.join(H,v)) for k,v in V.items()}
rows=[]
for v,la,ay in itertools.product(V,(160,170),(1.4,1.5,1.6)):
    c=base_cfg(); c.update(lookahead=la,ay=ay,decel=6.5,accel=1.5,use_far=True)
    r=libs[v].run(c,tr); rows.append(dict(v=v,la=la,ay=ay,**r))
json.dump(rows,open(os.path.join(H,'refine2.json'),'w',encoding='utf-8'))
for r in sorted(rows,key=lambda r:(r['off'],r['slip'],r['finish'])):
    print(json.dumps(r,ensure_ascii=False))
