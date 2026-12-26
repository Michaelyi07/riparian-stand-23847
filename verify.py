import bpy as b, math, sys
from mathutils import Vector
from pathlib import Path
from datetime import datetime
s=b.context.scene;obs=s.objects
def update():b.context.view_layer.update()
def center(o):return o.matrix_world.translation.copy()
def bounds(o):
 e=o.evaluated_get(b.context.evaluated_depsgraph_get())
 vs=[e.matrix_world@Vector(v) for v in e.bound_box]
 return [(min(v[i] for v in vs),max(v[i] for v in vs)) for i in range(3)]
print('CHECK',datetime.now().astimezone().isoformat(),b.app.version_string,b.app.build_hash)
assert b.app.version[:3]==(5,0,0) and s.camera and not b.data.libraries
assert not list(b.utils.blend_paths(absolute=True)),list(b.utils.blend_paths())
assert all(o.data.materials and all(o.data.materials) for o in obs if o.type=='MESH')
assert not b.data.actions
print('objects',len(obs),'materials',len(b.data.materials),'cameras',sum(o.type=='CAMERA' for o in obs),'external_files 0')
from mathutils.bvhtree import BVHTree
w=obs['Watershed'];m=w.modifiers[0];g=m.node_group
assert m.type=='NODES' and obs['Channel'].type=='CURVE'
def put(**kw):
 for n,v in kw.items():m[g.interface.items_tree[n.replace('_',' ')].identifier]=v
 w.update_tag();update()
def read(allpoints=False,**kw):
 put(Roots_only=True,All_candidates=allpoints,**kw)
 e=w.evaluated_get(b.context.evaluated_depsgraph_get());d=e.data
 at=d.attributes
 res={at['key'].data[i].value:(tuple(v.co),at['shore_m'].data[i].value,at['dry'].data[i].value,at['cos_up'].data[i].value,at['alder'].data[i].value,at['plant'].data[i].value) for i,v in enumerate(d.vertices)}
 assert len(res)==len(d.vertices)>0
 return res
def instances():
 put(Roots_only=False,All_candidates=False,Survey=False)
 return {(tuple(o.matrix_world.translation),o.object.data.name,tuple(round(x,6) for row in o.matrix_world for x in row)) for o in b.context.evaluated_depsgraph_get().object_instances if o.is_instance and o.object.data.name in ('Scots pine','Autumn alder')}
def match(rows):
 ins=instances();assert len(ins)==len(rows),(len(ins),len(rows))
 assert {(p,n) for p,n,t in ins}=={(r[0],'Autumn alder' if r[4] else 'Scots pine') for r in rows.values()}
 return ins
a=read(True);r=read()
print('nodes',len(g.nodes),'sample',len(a),'roots',len(r),'alder',sum(t[4] for t in r.values()))
assert {k:t for k,t in a.items() if t[2] and t[1]>=2 and t[3]>math.cos(math.radians(32))}==r
base=match(r)
w.data.calc_loop_triangles()
terrain=BVHTree.FromPolygons([v.co for v in w.data.vertices],[p.vertices[:] for p in w.data.loop_triangles],all_triangles=True)
gap=max(terrain.find_nearest(Vector(t[0]))[3] for t in r.values())
print("root distance",gap)
assert gap<1e-4
q=obs['Channel'].evaluated_get(b.context.evaluated_depsgraph_get());d=q.to_mesh()
vs=[v.co.copy() for v in d.vertices]
ct={}
for p in d.polygons:
 for e in p.edge_keys:ct[e]=ct.get(e,0)+1
edges=[(vs[i],vs[j]) for (i,j),n in ct.items() if n==1]
def dist(x):
 p=Vector((x[0],x[1],0))
 return min((p-(u+(v-u)*min(1,max(0,(p-u).dot(v-u)/(v-u).length_squared)))).length for u,v in edges)
err=max(abs(dist(t[0])-t[1]) for t in a.values())
assert err<.0001 and any(not t[2] for t in a.values())
q.to_mesh_clear()
print('max_root_gap_m %.7f bank_error_m %.7f'%(gap,err))
b5=read(Setback=5.0);expected={k:t for k,t in r.items() if t[1]>=5}
assert 0<len(b5)<len(r) and expected==b5
assert match(b5)<base
print('setback 5 m',len(b5),'removed',len(r)-len(b5),'minimum_m %.4f'%min(t[1] for t in b5.values()))
for ids in [sorted(r.keys()-b5.keys()),sorted(b5)]:
 k=ids[0];print('key',k,'xyz',tuple(round(x,3) for x in r[k][0]),'d %.4f'%r[k][1],'alder',r[k][4])
assert read(Setback=2.0)==r and match(r)==base
steep=read(Slope_limit=16.0);assert 0<len(steep)<len(r) and steep=={k:t for k,t in r.items() if t[3]>math.cos(math.radians(16))}
print('slope 16 deg',len(steep))
assert read(Slope_limit=32.0)==r
for weight in (0.,1.):
 z=read(Alder_fraction=weight);assert z.keys()==r.keys() and all(t[4]==bool(weight) for t in z.values());match(z)
 print('alder fraction',weight,'alder',sum(t[4] for t in z.values()))
assert read(Alder_fraction=.38)==r and match(r)==base
print('RESET PASS')
