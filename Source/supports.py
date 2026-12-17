from pathlib import Path
import numpy as np, trimesh as tr, manifold3d as m, math
root=Path(__file__).resolve().parent
out=root.parent/'Print with supports'
out.mkdir(exist_ok=True)
gap=.24
width=.56
step=.2
def shape(t):
 return m.Manifold(m.Mesh(np.array(t.vertices,dtype=np.float32),np.array(t.faces,dtype=np.uint32)))
def ribs(t,name):
 obj=shape(t)
 assert obj.status()==m.Error.NoError
 X,Y,Z=t.bounds[1]; chunks=[]
 # Sample narrow breakaway blades across X. Keep small holes free.
 for y in np.arange(1.33,Y,1.45 if "adapter" in name else 2.65):
  def ray(x,y):
   return obj.ray_cast((x,y,-1),(x,y,Z+1))
  def at(x):
   hits=ray(x,y)
   for j,h in enumerate(hits):
    if h.position[2]<.7:continue
    if 'adapter' in name and x<=13.5 and 12<y<82:
     if h.normal[2]>=-.01:continue
    elif h.normal[2]>=-math.sin(math.radians(55)):continue
    z=h.position[2]; prev=hits[j-1].position[2] if j else 0
    if prev>0 and ('clip' not in name and 'tray' not in name):continue
    if prev>0 and z-prev<6:continue
    if 'clip' in name:continue
    if 'spine' in name and y>112 and x>27 and x<54:continue
    if 'adapter' in name and x>19:continue
    samples=[ray(x,y+dy) for dy in (-.45,.45)]
    if any(len(a)<=j or abs(a[j].position[2]-z)>1.4 for a in samples):continue
    hi=min(z,*[a[j].position[2] for a in samples])
    lo=max(prev,*[a[j-1].position[2] for a in samples]) if j else 0
    hi=math.floor((hi-gap-(.19 if "adapter" in name else .02))/.12)*.12
    lo=math.ceil((lo+gap-.001)/.12)*.12 if lo>.01 else 0
    if hi-lo>1:return (lo,hi)
  vals=[at(x) for x in np.arange(.1,X,step)]+[None]
  start=0
  for i,v in enumerate(vals):
   if v is not None and (i==start or (abs(v[0]-vals[i-1][0])<.6 and abs(v[1]-vals[i-1][1])<.8)):continue
   a=start+2;b=i-2
   if b-a>=(8 if 'adapter' in name else 15):
    low=max(w[0] for w in vals[a:b])
    top=[w[1] for w in vals[a:b]]
    if min(top)>low+.55:
     pts=[(a*step,low),(b*step,low)]
     for k in reversed(range(a,b)):pts.extend([((k+1)*step,top[k-a]),(k*step,top[k-a])])
     rib=m.CrossSection([np.array(pts)]).simplify(.01).extrude(width).rotate((90,0,0)).translate((0,y+width/2,0))
     if low==0:
      w=1.12 if "adapter" in name else 1.62
      foot=m.Manifold.cube(((b-a)*step,w,.4)).translate((a*step,y-w/2,0))
      if obj.min_gap(foot,.5)>.32:rib=rib+foot
     if rib.volume()>0 and obj.min_gap(rib,.5)>.19:chunks.append(rib)
   start=i+int(v is None)
 if 'clip' in name:
  # Short breakaway walls through the open side window.
  for x in np.arange(25,47,2.55):
   wall=m.Manifold.cube((width,7.35,11.40)).translate((x,.3,6.84))
   if obj.min_gap(wall,.5)>.19:chunks.append(wall)
 return chunks
for f in [root.parent/'Clean parts'/(n+'.stl') for n in ['front_fan_tray','rear_fan_tray','front_retention_adapter','inboard_spine','rear_hold_down_clip']]:
 if '_fit_' in f.name:continue
 t=tr.load_mesh(f); parts=[t]; rr=ribs(t,f.name)
 for r in rr:
  u=r.to_mesh(); parts.append(tr.Trimesh(u.vert_properties[:,:3],u.tri_verts))
 path=out/f.name
 tr.util.concatenate(parts).export(path)
 q=tr.load_mesh(path)
 print(f.name,len(rr),q.is_volume,len(q.split()),round(q.volume-t.volume,1),flush=True)
 assert q.is_volume and len(q.split())==len(rr)+1




