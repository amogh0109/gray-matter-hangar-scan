"""Aggregate point outlier attribution by estimation method, never regional coverage."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import numpy as np
import igl

if __package__:
    from . import stream_eval as se
else:
    import stream_eval as se


def measure(root,mesh,paired):
    score=se.read_json(paired)
    fusion=se.read_json(root/'fusion.json')
    cloud=root/'mobile.ply'
    se.check(root.name==score['run'] and se.sha(mesh)==score['mesh_sha256'] and
             se.sha(cloud)==fusion['sha256']['mobile.ply']==score['sha256']['mobile.ply'],
             'Original score no longer matches')
    vertices,faces=igl.read_triangle_mesh(str(mesh))
    tree=igl.AABB()
    tree.init(vertices,faces)
    stats={}
    total=bad=0
    with cloud.open('rb') as f:
        n=se.header(f,cloud)
        for frame in fusion['frames']:
            count=frame['added']
            group=frame['registration']['method']
            row=stats.setdefault(group,dict(views=0,total=0,excluded=0))
            row['views']+=1
            se.check(total==frame['start'],'Wrong frame order')
            for offset in range(0,count,se.BLOCK):
                xyz=np.fromfile(f,dtype='<f4',count=min(se.BLOCK,count-offset)*3).reshape(-1,3)
                d2=tree.squared_distance(vertices,faces,xyz.astype(float))[0]
                se.check(np.isfinite(d2).all() and np.all(d2>=0),'Invalid distance')
                dropped=int(np.count_nonzero(d2>se.evaluate.LIMIT_M**2))
                total+=len(xyz)
                bad+=dropped
                row['total']+=len(xyz)
                row['excluded']+=dropped
        se.check(n==total==score['mobile_point_errors']['total'] and
                 bad==score['mobile_point_errors']['dropped'],'Exclusion mismatch')
    return dict(run=root.name,paired_sha256=se.sha(paired),fusion_sha256=se.sha(root/'fusion.json'),
                mobile_total=total,mobile_excluded=bad,by_pose_method=stats,
                time=datetime.now().astimezone().isoformat())


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('root','mesh','paired','output'):
        p.add_argument(k,type=Path)
    args=p.parse_args()
    summary=measure(args.root,args.mesh,args.paired)
    with args.output.open('x') as fp:
        json.dump(summary,fp,indent=2,allow_nan=False)
    print(summary)
