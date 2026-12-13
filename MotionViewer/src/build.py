"""Build a browser-only replay bundle from actual USD geometry and ava-motion-v1.
Build needs pxr/numpy; viewing needs only Python stdlib and a browser.
"""
import argparse, hashlib, json, shutil
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics, Gf
from trajectory import read


def transform(pos, quat):
    w,x,y,z = map(float,quat)
    n=np.linalg.norm([w,x,y,z])
    if not np.isfinite(n) or abs(n-1)>1e-3: raise ValueError('Invalid quaternion')
    w,x,y,z=np.array([w,x,y,z])/n
    t=np.eye(4)
    t[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    t[:3,3]=pos
    return t


def quat(q): return [q.GetReal(),*q.GetImaginary()]


def rotation(axis,angle):
    v=np.zeros(3);v['XYZ'.index(axis)]=np.sin(angle/2)
    return transform([0,0,0],[np.cos(angle/2),*v])


def forward(root, values, joints):
    poses={root[0]:root[1]}
    for j in joints:
        poses[j['child']]=poses[j['parent']]@j['a']@rotation(j['axis'],values[j['name']])@j['b_inv']
    return poses


def build(motion,usd,out):
    usd=Path(usd).resolve()
    meta,frames=read(motion)
    if meta['frame']!='simulation_world' or meta['root_semantics']!='root_link_not_com':
        raise ValueError('Unsupported coordinate/root semantics')
    if len(meta['env_ids'])!=1: raise ValueError('This viewer requires exactly one selected environment')
    if meta.get('usd_sha256') and meta['usd_sha256']!=hashlib.sha256(usd.read_bytes()).hexdigest(): raise ValueError('Asset fingerprint mismatch')
    stage=Usd.Stage.Open(str(usd))
    if not stage: raise ValueError('Cannot open USD')
    if UsdGeom.GetStageUpAxis(stage)!='Z' or UsdGeom.GetStageMetersPerUnit(stage)!=1: raise ValueError('Expected meter/Z-up asset')
    bodies={p.GetName():p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    if len(bodies)!=len(meta['body_names']) or set(bodies)!=set(meta['body_names']): raise ValueError('Asset body name mismatch')
    cache=UsdGeom.XformCache()
    rest={n:np.array(cache.GetLocalToWorldTransform(p),dtype=float).T for n,p in bodies.items()}
    joints=[]
    for p in stage.Traverse():
        if not p.IsA(UsdPhysics.RevoluteJoint): continue
        j=UsdPhysics.RevoluteJoint(p)
        if not j.GetJointEnabledAttr().Get() or j.GetExcludeFromArticulationAttr().Get(): raise ValueError('Disabled/excluded joint unsupported')
        parent=stage.GetPrimAtPath(j.GetBody0Rel().GetTargets()[0]).GetName()
        child=stage.GetPrimAtPath(j.GetBody1Rel().GetTargets()[0]).GetName()
        joints.append(dict(name=p.GetName(),parent=parent,child=child,axis=j.GetAxisAttr().Get(),
          a=transform(j.GetLocalPos0Attr().Get(),quat(j.GetLocalRot0Attr().Get())),
          b_inv=np.linalg.inv(transform(j.GetLocalPos1Attr().Get(),quat(j.GetLocalRot1Attr().Get())))))
    if set(j['name'] for j in joints)!=set(meta['joint_names']): raise ValueError('Asset joint name mismatch')
    ordered=[];known={meta['root_link_name']}
    while joints:
        ready=[j for j in joints if j['parent'] in known]
        if not ready: raise ValueError('Invalid joint tree')
        for j in ready:
            if j['child'] in known: raise ValueError('Multiple parents')
            ordered.append(j);known.add(j['child']);joints.remove(j)
    if known!=set(bodies): raise ValueError('Disconnected body')
    zero=forward((meta['root_link_name'],rest[meta['root_link_name']]),dict.fromkeys(meta['joint_names'],0.),ordered)
    rest_error=max(float(np.max(np.abs(zero[n]-rest[n]))) for n in bodies)
    if rest_error>1e-4: raise ValueError(f'USD zero-pose FK mismatch {rest_error}')
    out=Path(out)
    out.mkdir(parents=True,exist_ok=False)
    shutil.copytree(Path(__file__).parent/'web',out,dirs_exist_ok=True)
    shutil.copy2(Path(__file__).parent/'serve.py',out/'serve.py')
    shutil.copytree(motion,out/'source-motion')
    meshes=[];offset=0
    with (out/'geometry.bin').open('wb') as file:
        for p in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
            if not p.IsA(UsdGeom.Mesh): continue
            image=UsdGeom.Imageable(p)
            if image.ComputePurpose() not in ('default','render') or image.ComputeVisibility()=='invisible': continue
            if p.HasAPI(UsdPhysics.CollisionAPI):continue
            parent=p
            while parent and not parent.HasAPI(UsdPhysics.RigidBodyAPI):parent=parent.GetParent()
            if not parent:raise ValueError('Visual outside robot rigid bodies')
            name=parent.GetName();mesh=UsdGeom.Mesh(p)
            local=np.linalg.inv(rest[name])@np.array(cache.GetLocalToWorldTransform(p),dtype=float).T
            vertices=np.asarray(mesh.GetPointsAttr().Get(),dtype=float)
            vertices=(vertices@local[:3,:3].T+local[:3,3]).astype('<f4')
            ids=list(mesh.GetFaceVertexIndicesAttr().Get());counts=list(mesh.GetFaceVertexCountsAttr().Get());tri=[];cursor=0
            for count in counts:
                if count!=3:raise ValueError('Non-triangle mesh requires explicit triangulation')
                tri.extend(ids[cursor:cursor+count]);cursor+=count
            indices=np.asarray(tri,dtype='<u4')
            if mesh.GetOrientationAttr().Get()=='leftHanded': indices=indices.reshape(-1,3)[:,::-1].flatten()
            meshes.append(dict(body=meta['body_names'].index(name),position_offset=offset,position_count=vertices.size,index_offset=offset+vertices.nbytes,index_count=indices.size))
            file.write(vertices.tobytes());file.write(indices.tobytes());offset+=vertices.nbytes+indices.nbytes
    if len(meshes)!=len(bodies): raise ValueError('Expected exactly one visible mesh per body')
    matrices=[]
    for f in frames:
        poses=forward((meta['root_link_name'],transform(f['root_pos_w_m'],f['root_quat_wxyz'])),dict(zip(meta['joint_names'],f['joint_pos_rad'])),ordered)
        matrices.extend([poses[n].T for n in meta['body_names']]) # column-major Three.js
    np.asarray(matrices,dtype='<f4').tofile(out/'poses.bin')
    # Root state must survive serialization within float32 precision.
    loaded=np.fromfile(out/'poses.bin',dtype='<f4').reshape(len(frames),len(bodies),4,4)
    root_index=meta['body_names'].index(meta['root_link_name'])
    root_error=max(float(np.max(np.abs(loaded[i,root_index].T-transform(f['root_pos_w_m'],f['root_quat_wxyz'])))) for i,f in enumerate(frames))
    data=dict(schema='ava-browser-replay-v1',manifest=meta,frames=frames,meshes=meshes,
       reconstruction='Rigid-link forward kinematics from recorded joint angles and root-link pose; no physics',
       usd_sha256=hashlib.sha256(Path(usd).read_bytes()).hexdigest(),
       assets={str(Path(l.realPath).relative_to(Path(usd).parent)):hashlib.sha256(Path(l.realPath).read_bytes()).hexdigest() for l in stage.GetUsedLayers() if l.realPath},
       validation={'zero_pose_max_matrix_error':rest_error,'recorded_root_float32_max_error':root_error,'frames':len(frames),'resets':sum(f['phase']=='reset' for f in frames)})
    (out/'replay.json').write_text(json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False))
    print(json.dumps(data['validation'],indent=2))
    return data

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--motion',type=Path,required=True);p.add_argument('--usd',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();build(a.motion,a.usd,a.output)
