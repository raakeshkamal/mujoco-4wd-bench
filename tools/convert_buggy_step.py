#!/usr/bin/env python3
"""Convert '4WD arduino buggy.stp' to MuJoCo STL groups.

The STEP is a 44-component named assembly. Component names give us the
chassis plates, 4 wheels, 4 gearboxes, standoffs, mounts and fasteners.
Wheels are split into tire + rim by radius; all other parts are grouped by
material role. Coordinates: CAD has X across, Y forward, Z up (mm).
Output: X forward, Y left, Z up (m), origin under chassis centre, ground z=0.
"""
from pathlib import Path
import math
import re
import tempfile
import time

import numpy as np
import trimesh
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
from OCP.OCP.collections import Sequence_TDF_Label

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "assets/buggy_4wd/cad/4WD arduino buggy.stp"
OUT = ROOT / "assets/buggy_4wd/assets/car"

DEFLECTION = 0.3  # mm
ANGULAR = 0.3     # rad
RIM_RADIUS = 0.0245  # m, split wheel triangles into tire (outer) vs rim (inner)

# CAD global frame anchors (mm)
CENTER_X = -187.15  # lateral centre of chassis (old X)
GROUND_Z = -19.3    # actual lowest wheel point (old Z, from tessellated solids)

TARGETS = {
    "chassis_top": 6000,
    "chassis_bottom": 3000,
    "motors": 6000,
    "standoffs": 1200,
    "mounts": 1800,
    "steel": 2500,
    "wheel_left_tire": 5000,
    "wheel_left_rim": 2600,
    "wheel_right_tire": 5000,
    "wheel_right_rim": 2600,
}


def name_of(lab):
    a = TDataStd_Name()
    if lab.FindAttribute(TDataStd_Name.GetID_s(), a):
        return a.Get().ToExtString()
    return ""


def bbox_center(shape):
    bb = Bnd_Box()
    BRepBndLib.Add_s(shape, bb)
    lo, hi = bb.CornerMin(), bb.CornerMax()
    return np.array([(lo.X() + hi.X()) / 2, (lo.Y() + hi.Y()) / 2, (lo.Z() + hi.Z()) / 2])


def to_mujoco(v):  # v (N,3) in CAD mm
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    return np.column_stack((y / 1000.0,
                            (-x + CENTER_X) / 1000.0,
                            (z - GROUND_Z) / 1000.0))


def decimate(mesh, target):
    m = trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=True)
    if len(m.faces) > target:
        m = m.simplify_quadric_decimation(face_count=target)
    return m


def main():
    t0 = time.time()
    OUT.mkdir(parents=True, exist_ok=True)
    for stale in OUT.glob('*.stl'):
        stale.unlink()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    r = STEPCAFControl_Reader()
    r.SetColorMode(True)
    r.SetNameMode(True)
    assert r.ReadFile(str(SRC)) is not None
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    free = Sequence_TDF_Label()
    st.GetFreeShapes(free)
    comps = Sequence_TDF_Label()
    XCAFDoc_ShapeTool.GetComponents_s(free.Value(1), comps)
    print(f"components: {comps.Length()} ({time.time() - t0:.1f}s)", flush=True)

    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    tmpdir = Path(tempfile.mkdtemp(prefix="buggy_"))

    groups = {k: [] for k in TARGETS}
    wheel_parts = {"left": {}, "right": {}}
    for i in range(1, comps.Length() + 1):
        lab = comps.Value(i)
        nm = name_of(lab)
        shp = XCAFDoc_ShapeTool.GetShape_s(lab)
        BRepMesh_IncrementalMesh(shp, DEFLECTION, False, ANGULAR, True)
        tmp = tmpdir / f"comp_{i}.stl"
        writer.Write(shp, str(tmp))
        v, f = trimesh.load(tmp, force="mesh", process=False).vertices, None
        mesh = trimesh.load(tmp, force="mesh", process=False)
        v = np.asarray(mesh.vertices, dtype=np.float64)
        f = np.asarray(mesh.faces, dtype=np.int64)
        vm = to_mujoco(v)

        if "wheel" in nm:
            center = (vm.min(axis=0) + vm.max(axis=0)) / 2.0
            cx, cy, cz = center
            local = vm - center
            # wheel axle is lateral (local Y); radial distance is in local X-Z
            tri = local[f]
            rad = np.linalg.norm(tri[:, :, [0, 2]].mean(axis=1), axis=1)
            side = "left" if cy > 0 else "right"
            front = cx > 0
            for part, mask in (("tire", rad > RIM_RADIUS), ("rim", rad <= RIM_RADIUS)):
                faces = f[mask]
                if not len(faces):
                    continue
                used = np.unique(faces)
                remap = np.full(len(local), -1, dtype=np.int64)
                remap[used] = np.arange(len(used))
                # keep front wheels only; rear reuses the same local mesh
                if front:
                    wheel_parts.setdefault(side, {}).setdefault(part, []).append(
                        trimesh.Trimesh(vertices=local[used], faces=remap[faces], process=False))
            print(f"  wheel {i}: name={nm!r} side={side} front={front} center=({cx:+.3f},{cy:+.3f},{cz:.3f})", flush=True)
            continue

        meshx = trimesh.Trimesh(vertices=vm, faces=f, process=False)
        if "chassis" in nm:
            key = "chassis_top" if nm.rstrip().endswith(":2") else "chassis_bottom"
        elif "Motor_Gear_Box" in nm:
            key = "motors"
        elif "brass standoff" in nm:
            key = "standoffs"
        elif "motor mount" in nm:
            key = "mounts"
        elif "screw" in nm or "nut" in nm:
            key = "steel"
        else:
            print("  unmapped", nm, flush=True)
            continue
        groups[key].append(meshx)

    def write_group(name, meshes):
        m = trimesh.util.concatenate(meshes)
        m = decimate(m, TARGETS[name])
        p = OUT / f"{name}.stl"
        m.export(p)
        b = m.bounds
        print(f"{name:18s} {len(m.faces):6d} tris {p.stat().st_size/1e6:5.2f} MB  "
              f"x[{b[0,0]:.3f},{b[1,0]:.3f}] y[{b[0,1]:.3f},{b[1,1]:.3f}] z[{b[0,2]:.3f},{b[1,2]:.3f}]", flush=True)

    for name, meshes in groups.items():
        if meshes:
            write_group(name, meshes)
    for side in ("left", "right"):
        for part in ("tire", "rim"):
            meshes = wheel_parts.get(side, {}).get(part)
            if meshes:
                write_group(f"wheel_{side}_{part}", meshes)
    print(f"done in {time.time() - t0:.1f}s -> {OUT}")


if __name__ == "__main__":
    main()
