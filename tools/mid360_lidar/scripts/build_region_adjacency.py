#!/usr/bin/python3
"""从三维标签接触生成候选邻区；不是通行拓扑，部署前可人工审核边。"""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from build_keyframe_library import sha256
from region_profiles import ROOT

def main():
 p=argparse.ArgumentParser();p.add_argument('--index',type=Path,default=ROOT/'reference_maps/region_tracking');p.add_argument('--output',type=Path,default=ROOT/'config/region_adjacency.json');p.add_argument('--distance',type=float,default=.75);p.add_argument('--min-contact-points',type=int,default=20);a=p.parse_args()
 m=json.loads((a.index/'manifest.json').read_text())
 if sha256(a.index/'regions.npz')!=m['index_sha256']:raise ValueError('index checksum mismatch')
 z=np.load(a.index/'regions.npz');xyz=z['xyz'];labels=z['labels'];points={i:xyz[labels==i] for i in range(1,14)}
 trees={i:cKDTree(v) for i,v in points.items()};edges=[];graph={i:[] for i in points}
 for i in points:
  for j in range(i+1,14):
   distances,_=trees[j].query(points[i],distance_upper_bound=a.distance)
   reverse,_=trees[i].query(points[j],distance_upper_bound=a.distance)
   support=min(int(np.isfinite(distances).sum()),int(np.isfinite(reverse).sum()))
   if support>=a.min_contact_points:
    edges.append(dict(a=i,b=j,contact_points=support,min_distance=float(np.min(distances))))
    graph[i].append(j);graph[j].append(i)
 a.output.write_text(json.dumps(dict(schema_version=1,map_sha256=m['map_sha256'],index_sha256=m['index_sha256'],source='3D label contact; candidate adjacency, not certified traversability',distance_m=a.distance,min_contact_points=a.min_contact_points,neighbors=graph,edges=edges),ensure_ascii=False,indent=2)+'\n')
 print('候选邻接边',[(x['a'],x['b']) for x in edges])
if __name__=='__main__':main()
