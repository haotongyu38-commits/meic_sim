"""Embed measured V5 poses in the offline Nuwa arena, without changing match rules."""
import json
import sys
from pathlib import Path

import numpy as np
from gear_film import mj, visual_model, ROOT
from physim.tristar_trial import trial, OUT


def rounded(a):
    return np.round(a.astype(float), 6).tolist()


def export():
    model = visual_model(OUT, arena=True)
    data = mj.MjData(model)
    geoms, meshes, ids = [], {}, []
    for i in range(model.ngeom):
        g = model.geom(i)
        b = int(g.bodyid[0])
        if b == 0 or g.group[0] == 3:
            continue
        if b not in ids:
            ids.append(b)
        typ = mj.mjtGeom(g.type[0]).name.removeprefix('mjGEOM_')
        idx = int(g.dataid[0])
        if typ == 'MESH' and idx not in meshes:
            v, f = model.mesh_vertadr[idx], model.mesh_faceadr[idx]
            meshes[idx] = [rounded(model.mesh_vert[v:v+model.mesh_vertnum[idx]].flatten()),
                           model.mesh_face[f:f+model.mesh_facenum[idx]].flatten().tolist()]
        assert typ in ('BOX','CYLINDER','MESH'), typ
        geoms.append([ids.index(b),typ,idx,rounded(g.size),rounded(g.pos),rounded(g.quat),rounded(g.rgba)])
    assert ids[0] == model.body('base_link').id
    clips = {}
    for section in ['entry', 'upper']:
        frames = []
        def capture(m,d,loads):
            if round(d.time*1000)%40 != 1:
                return
            for j in range(m.njnt):
                name=m.joint(j).name
                data.joint(name).qpos[:]=d.joint(name).qpos
            mj.mj_forward(model,data)
            poses=np.concatenate((data.xpos[ids],data.xquat[ids]),axis=1)
            frames.append([round(d.time,3),rounded(poses),np.round(loads[4:],1).tolist()])
        result=trial(section,observer=capture)
        assert result['reason']=='settled', result
        clips[section]=dict(frames=frames,confirmed=result['paired_confirmed_s'])
    return dict(meshes=meshes,geoms=geoms,clips=clips)


if __name__ == '__main__':
    html=(ROOT/'Nuwa-R1/Nuwa-R1.html').read_text()
    assert 'id="br-v5-data"' not in html and 'br-v5-data' in html, 'Build the updated offline app first'
    payload=json.dumps(export(),separators=(',',':'),allow_nan=False)
    Path(sys.argv[1]).write_text(html.replace('</head>',f'<script type="application/json" id="br-v5-data">{payload}</script></head>',1))
