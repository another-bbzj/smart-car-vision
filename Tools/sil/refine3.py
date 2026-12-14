import itertools,json,os,sys
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from sim import Sil,build_track,base_cfg
H=os.path.dirname(os.path.abspath(__file__)); tr=build_track(); lib=Sil(os.path.join(H,'libtrack.dll'))
rows=[]
for la,ay,dec in itertools.product((162,166,170,174),(1.42,1.46,1.50,1.54),(6.0,6.5,7.0)):
    c=base_cfg(); c.update(lookahead=la,ay=ay,decel=dec,accel=1.5,use_far=True)
    r=lib.run(c,tr); rows.append(dict(la=la,ay=ay,dec=dec,**r))
json.dump(rows,open(os.path.join(H,'refine3.json'),'w',encoding='utf-8'))
for cap in (90,120,150):
    sel=sorted((r for r in rows if r['off']==0 and r['slip']<=cap and r['max_e']<=0.08),key=lambda r:r['finish'])
    print('--- slip<=%d count=%d'%(cap,len(sel)))
    for r in sel[:5]: print(json.dumps(r,ensure_ascii=False))
