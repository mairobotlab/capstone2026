"""Reduce display meshes only; original CAD/print meshes are never rewritten."""
import base64
import gzip
import json
from pathlib import Path
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy
from scipy.spatial import cKDTree


def compact(data):
    # Repeated purchased components share one display tessellation only when
    # matching semantic IDs and centred vertex clouds agree within0.4mm.
    # This is a display equivalence, never a CAD fit/provenance assertion.
    seen, shared = {}, []
    for rows in data['modules'].values():
        for row in rows:
            if row['kind']=='PRINT': continue
            key=(row['name'].split('_',1)[1],row['role'],row['kind'])
            geo=data['geometries'][row['g']]
            v=np.frombuffer(base64.b64decode(geo['v']),dtype='<i2').reshape(-1,3)*data['scale_mm']
            if key not in seen: seen[key]=(row['g'],v,row['name']);continue
            idx,prior,name=seen[key]
            if idx==row['g']:continue
            error=max(float(cKDTree(prior).query(v)[0].max()),float(cKDTree(v).query(prior)[0].max()))
            if error<=.4:
                shared.append({'part':row['name'],'display_from':name,'centred_vertex_cloud_distance_mm':error})
                row['g']=idx
    used=sorted({r['g'] for rows in data['modules'].values() for r in rows})
    remap={old:new for new,old in enumerate(used)}
    data['geometries']=[data['geometries'][i] for i in used]
    for rows in data['modules'].values():
        for row in rows:row['g']=remap[row['g']]
    usage = {}
    for rows in data['modules'].values():
        for row in rows: usage.setdefault(row['g'], row)
    counts = []
    for i, geo in enumerate(data['geometries']):
        v = np.frombuffer(base64.b64decode(geo['v']),dtype='<i2').reshape(-1,3).astype(np.float32)*data['scale_mm']
        f = np.frombuffer(base64.b64decode(geo['f']),dtype='<u2').reshape(-1,3)
        row = usage[i]
        target = 2200 if row['kind']=='PRINT' else 1200 if row['role']=='motor' else 900 if row['role'] in ['wheel','lidar','motor_driver'] else 240
        original = len(f)
        if original > target:
            points = vtk.vtkPoints(); points.SetData(numpy_to_vtk(v,deep=True))
            cells = vtk.vtkCellArray()
            cells.SetCells(len(f),numpy_to_vtkIdTypeArray(np.column_stack((np.full(len(f),3),f)).astype(np.int64).ravel(),deep=True))
            source = vtk.vtkPolyData();source.SetPoints(points);source.SetPolys(cells)
            dec = vtk.vtkDecimatePro();dec.SetInputData(source)
            dec.SetTargetReduction(1-target/original);dec.PreserveTopologyOn();dec.SplittingOff();dec.BoundaryVertexDeletionOff()
            dec.SetFeatureAngle(35);dec.SetErrorIsAbsolute(1);dec.SetAbsoluteError(.25);dec.Update()
            result=dec.GetOutput()
            v=vtk_to_numpy(result.GetPoints().GetData())
            f=vtk_to_numpy(result.GetPolys().GetData()).reshape(-1,4)[:,1:]
            geo['v']=base64.b64encode(np.rint(v/data['scale_mm']).astype('<i2').tobytes()).decode()
            geo['f']=base64.b64encode(f.astype('<u2').tobytes()).decode()
        counts.append({'geometry':i,'before':original,'after':len(f)})
    data['display_simplification']={'only_for_viewer':True,'method':'vtkDecimatePro, preserve topology, boundary vertex deletion disabled',
                                    'configured_absolute_error_mm':.25,'counts':counts,
                                    'shared_repeated_product_display_meshes':shared,
                                    'not_used_for_fit_or_printing':True}
    return data


if __name__=='__main__':
    out=Path(__file__).resolve().parents[1]/'easy-assembly'
    data=json.loads(gzip.decompress((out/'display-data.json.gz').read_bytes()))
    data=compact(data)
    raw=gzip.compress(json.dumps(data,ensure_ascii=False,separators=(',',':')).encode(),compresslevel=9,mtime=0)
    (out/'compact-display-data.json.gz').write_bytes(raw)
    fragment=Path(__file__).with_name('easy_assembly_fragment.html').read_text().replace('/*MESH_PAYLOAD*/',base64.b64encode(raw).decode())
    (out/'mascot-assembly.html').write_text(fragment)
    print('Inline bytes:',len(fragment.encode()),'unique triangles:',sum(q['after'] for q in data['display_simplification']['counts']))
    assert len(fragment.encode())<1_000_000
