#!/usr/bin/env python3
"""RoboDIY 3D printer: design files -> manufacturability and mount checks -> a physics model of the printed part.

A solver submits a design directory:
    design.json   {"name", "mount": "finger_pair"|"flange_tool", "material": "PA12"|"TPU95A",
                   "source": "design.py"|"part.stl"|"part.obj", "tcp_mm": [x,y,z],
                   optional "vacuum_cup": {"center_mm":[x,y,z], "lip_diameter_mm": d}  (flange_tool only),
                   optional "notes"}
    design.py     def build(): return a trimesh.Trimesh or manifold3d.Manifold in MILLIMETRES (mount frame)
    or part.stl / part.obj in millimetres (mount frame)
The printer checks manufacturability and the mount interface, then "prints": it writes a USD with the visual
mesh, a CoACD convex decomposition for collision, the material friction, and mass/inertia from volume x density.
Nothing here repairs or alters a design: a design that fails a check is rejected, with the reasons.

usage: printer.py check <design_dir> --out <out_dir>      (checks + USD + report.json + render.png)
       printer.py template finger_pair|flange_tool <dir>   (writes an example design)
"""
from __future__ import annotations
import argparse, hashlib, json, math, os, re, subprocess, sys, tempfile, time
# The collision decomposition runs with a fixed number of threads wherever the printer runs (the agent's
# ./print_check.sh, the dry-run service, the verifier), so a design decomposes the same way everywhere.
PRINT_THREADS = 8
os.environ["OMP_NUM_THREADS"] = str(PRINT_THREADS)
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
VERSION = "robodiy-printer/0.2 (CoACD threshold 0.01, <= 256 hulls)"
MATERIALS = {
    "PA12": {"density_kg_m3": 1010.0, "mu_static": 0.40, "mu_dynamic": 0.35, "color": (0.80, 0.79, 0.75), "roughness": 0.8,
             "note": "SLS nylon 12, rigid"},
    "TPU95A": {"density_kg_m3": 1210.0, "mu_static": 1.00, "mu_dynamic": 0.90, "color": (0.16, 0.17, 0.19), "roughness": 0.9,
               "note": "TPU Shore 95A; simulated as a rigid body with high friction (no compliance)"},
}
BUILD_VOLUME_MM = (220.0, 220.0, 250.0)
MIN_WALL_MM = 1.2
MASS_LIMIT_KG = {"finger_pair": 0.25, "flange_tool": 0.8}          # per printed part
# solid material required here (the carriage clamp / flange adapter), mount frame, mm
MOUNT_PAD_MM = {"finger_pair": ((-9.0, 9.0), (0.0, 16.0), (0.0, 3.0)), "flange_tool": ((-15.0, 15.0), (-20.0, 20.0), (0.0, 4.0))}
FINGER_FORCE_N = 70.0          # Franka Hand continuous grip force per jaw with the 54 mm stock fingers
FINGER_FORCE_REF_LEVER_MM = 60.0
ALLOWED_IMPORTS = {"math", "numpy", "trimesh", "manifold3d"}
MOUNT_DOC = {
    "finger_pair": "LEFT finger in the finger frame: origin = centre of the carriage clamp face; +z from the hand toward "
                   "the fingertip; +y outward (away from the other finger); the stock gripping plane is y=0. All geometry "
                   "must have y >= 0 and z >= 0. The right finger is the mirror image (y -> -y). Jaw stroke: the two y=0 "
                   "planes open 0..80 mm. Grip force per jaw = 70 N x min(1, 60 mm / tcp_z).",
    "flange_tool": "Rigid tool in the flange frame: origin = centre of the hand's lower face (where the stock fingers "
                   "mount; 66 mm below the wrist flange); +z away from the hand; y = the former jaw axis. All geometry must "
                   "have z >= 0. The stock fingers are parked while a flange tool is mounted. A declared vacuum_cup turns "
                   "it into a vacuum tool (modeled vacuum, holding force <= 60 N, attach only after a measured seal check).",
}


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def static_check(src):
    bad = []
    for m in re.finditer(r"^\s*(?:from\s+([\w.]+)\s+import|import\s+([\w., ]+))", src, re.M):
        mods = [m.group(1)] if m.group(1) else [x.strip().split(" as ")[0] for x in m.group(2).split(",")]
        for mod in mods:
            if mod.split(".")[0] not in ALLOWED_IMPORTS:
                bad.append(f"import of '{mod}' not allowed (allowed: {sorted(ALLOWED_IMPORTS)})")
    if "__" in src: bad.append("dunder names are not allowed")
    for kw in ["open(", "exec(", "eval(", "compile(", "getattr(", "setattr(", "globals(", "locals(", "vars(", "breakpoint(", ".export(", "load("]:
        if kw in src: bad.append(f"'{kw[:-1]}' is not allowed in design.py")
    if "def build(" not in src: bad.append("design.py must define build()")
    return bad


RUNNER = r'''
import sys, importlib.util, numpy as np
spec = importlib.util.spec_from_file_location("design", sys.argv[1]); mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
obj = mod.build()
try:
    import manifold3d
    if isinstance(obj, manifold3d.Manifold):
        m = obj.to_mesh(); v = np.asarray(m.vert_properties)[:, :3]; f = np.asarray(m.tri_verts)
        import trimesh; obj = trimesh.Trimesh(v, f, process=True)
except ImportError:
    pass
import trimesh
if not isinstance(obj, trimesh.Trimesh): raise SystemExit("build() must return trimesh.Trimesh or manifold3d.Manifold")
obj.export(sys.argv[2])
'''


def load_design(ddir):
    import trimesh
    # design.py is run with its cwd set to a scratch directory below, so its path has to be absolute: a relative
    # design_dir (./print_check.sh designs/<name>, as printer.md documents it) would not resolve there.
    ddir = Path(ddir).resolve()
    d = json.loads((ddir / "design.json").read_text())
    src = ddir / d.get("source", "design.py")
    if not src.exists():
        raise ValueError(f"source file {src.name} not found")
    if src.suffix == ".py":
        bad = static_check(src.read_text())
        if bad:
            raise ValueError("design.py rejected: " + "; ".join(bad))
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "part.stl"
            cmd = [sys.executable, "-I", "-c", RUNNER, str(src), str(out)]
            user = os.environ.get("ROBODIY_DESIGN_USER")
            if user and os.geteuid() == 0:            # the design's own code runs as an unprivileged user of its own
                import pwd
                pw = pwd.getpwnam(user); os.chown(td, pw.pw_uid, pw.pw_gid)
                cmd = ["setpriv", f"--reuid={user}", f"--regid={user}", "--clear-groups", "--reset-env", "--",
                       "env", "OMP_NUM_THREADS=1", "HOME=" + td] + cmd
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=180, cwd=td)
            if p.returncode != 0 or not out.exists():
                raise ValueError("design.py build() failed: " + (p.stderr or p.stdout)[-1500:])
            mesh = trimesh.load(out, force="mesh", process=True)
    elif src.suffix.lower() in (".stl", ".obj"):
        mesh = trimesh.load(src, force="mesh", process=True)
    else:
        raise ValueError("source must be design.py, .stl or .obj")
    return d, mesh, src


def wall_thickness(mesh, n=3000, seed=0):
    """Ray-based thickness: from surface samples, cast inward along -normal to the next surface."""
    import trimesh
    pts, fid = trimesh.sample.sample_surface_even(mesh, n, seed=seed)
    nrm = mesh.face_normals[fid]
    origins = pts - nrm * 1e-3
    locs, idx_ray, _ = mesh.ray.intersects_location(origins, -nrm, multiple_hits=True)
    th = np.full(len(pts), np.inf)
    for loc, r in zip(locs, idx_ray):
        dd = float(np.linalg.norm(loc - origins[r]))
        if dd > 1e-3 and dd < th[r]: th[r] = dd
    th = th[np.isfinite(th)]
    return th


def render(meshes, path, title):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(12, 6), dpi=110)
    allv = np.vstack([m.vertices for m, _ in meshes])
    lo, hi = allv.min(0), allv.max(0); c = (lo + hi) / 2; r = (hi - lo).max() / 2 * 1.1
    light = np.array([0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
    for k, (elev, azim) in enumerate([(25, -60), (0, -90)]):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        for m, col in meshes:
            tri = m.vertices[m.faces]
            if len(tri) > 60000:
                tri = tri[:: int(np.ceil(len(tri) / 60000))]
            nn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nn /= np.linalg.norm(nn, axis=1, keepdims=True) + 1e-12
            shade = 0.35 + 0.65 * np.clip(nn @ light, 0, 1)
            fc = np.clip(np.outer(shade, col), 0, 1)
            ax.add_collection3d(Poly3DCollection(tri, facecolors=fc, edgecolor="none"))
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.view_init(elev, azim); ax.set_xlabel("x mm"); ax.set_ylabel("y mm"); ax.set_zlabel("z mm (away from hand)")
        ax.invert_zaxis()
    fig.suptitle(title); fig.tight_layout(); fig.savefig(path); plt.close(fig)


def convex_decomp(mesh, most=256):
    """The convex pieces of the collision shape. most: a hexagon socket needs 70 to 200 pieces; with 64 one of them bridged a corner of its pocket by up to two millimetres."""
    import coacd, trimesh
    coacd.set_log_level("error")
    cm = coacd.Mesh(mesh.vertices.astype(np.float64), mesh.faces.astype(np.int64))
    # threshold: finer than the coarse default (0.03/32) so cavities (sockets, bores) keep their shape. preprocess "off":
    # the mesh is closed (checked above). With "auto" CoACD calls a union with flush faces (a 30 mm block on the 30 mm
    # mount pad) not manifold, replaces it by a voxel surface of 70,000 triangles and then cuts that up for an hour.
    parts = coacd.run_coacd(cm, threshold=0.01, max_convex_hull=most, preprocess_mode="off", seed=0)
    hulls = [trimesh.Trimesh(v, f, process=True) for v, f in parts]
    return [h for h in hulls if len(h.faces) >= 4]


def into_cavities(mesh, hulls, n=4000):
    """How far the collision pieces reach into open space of the drawing (a piece can bridge an inner corner): (mm, where)."""
    import manifold3d as m3, trimesh
    solid = lambda m: m3.Manifold(m3.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
    g = (m3.Manifold.batch_boolean([solid(h.convex_hull) for h in hulls], m3.OpType.Add) - solid(mesh)).to_mesh()
    if not len(g.tri_verts): return 0.0, None
    extra = trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=False)
    pts, _ = trimesh.sample.sample_surface(extra, n, seed=0)
    d = trimesh.proximity.closest_point(mesh, pts)[1]; k = int(np.argmax(d))
    return float(d[k]), pts[k]


def write_usd(out, parts, d, mat):
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Sdf, Gf, Vt
    stage = Usd.Stage.CreateNew(str(out / "tool.usda"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Tool"); stage.SetDefaultPrim(root.GetPrim())
    looks = "/Tool/Looks"
    vis = UsdShade.Material.Define(stage, looks + "/Visual"); sh = UsdShade.Shader.Define(stage, looks + "/Visual/Surface")
    sh.CreateIdAttr("UsdPreviewSurface"); sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*mat["color"]))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(mat["roughness"]); sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    vis.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    pm = UsdShade.Material.Define(stage, looks + "/Physics"); api = UsdPhysics.MaterialAPI.Apply(pm.GetPrim())
    api.CreateStaticFrictionAttr(mat["mu_static"]); api.CreateDynamicFrictionAttr(mat["mu_dynamic"]); api.CreateRestitutionAttr(0.0)
    def mesh_prim(path, m):
        g = UsdGeom.Mesh.Define(stage, path)
        g.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, v)) for v in m.vertices * 1e-3]))
        g.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(m.faces))); g.CreateFaceVertexIndicesAttr(Vt.IntArray([int(i) for i in m.faces.ravel()]))
        g.CreateSubdivisionSchemeAttr("none")
        return g
    for side, (vm, hulls) in parts.items():
        base = f"/Tool/{side}"; UsdGeom.Xform.Define(stage, base)
        v = mesh_prim(base + "/Visual", vm); UsdShade.MaterialBindingAPI.Apply(v.GetPrim()).Bind(vis)
        UsdGeom.Xform.Define(stage, base + "/Collision")
        for k, h in enumerate(hulls):
            c = mesh_prim(f"{base}/Collision/Hull{k:02d}", h)
            UsdPhysics.CollisionAPI.Apply(c.GetPrim()); UsdPhysics.MeshCollisionAPI.Apply(c.GetPrim()).CreateApproximationAttr("convexHull")
            UsdGeom.Imageable(c).CreatePurposeAttr("guide")
            UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(pm, UsdShade.Tokens.weakerThanDescendants, "physics")
    root.GetPrim().SetCustomDataByKey("robodiy_printer", {"version": VERSION, "mount": d["mount"], "material": d["material"], "name": d.get("name", "")})
    stage.GetRootLayer().Save()


def check(ddir, out):
    import trimesh
    ddir, out = Path(ddir), Path(out); out.mkdir(parents=True, exist_ok=True)
    rep = {"printer": VERSION, "design_dir": str(ddir), "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "checks": {}, "ok": False}
    try:
        d, mesh, src = load_design(ddir)
    except Exception as e:
        rep["error"] = str(e)[:2000]
        (out / "report.json").write_text(json.dumps(rep, indent=1)); return rep
    rep["design"] = d; rep["hashes"] = {"design.json": sha256(ddir / "design.json"), src.name: sha256(src)}
    C = rep["checks"]
    mount = d.get("mount"); matname = d.get("material")
    C["mount_type"] = {"ok": mount in MOUNT_PAD_MM, "value": mount, "allowed": sorted(MOUNT_PAD_MM)}
    C["material"] = {"ok": matname in MATERIALS, "value": matname, "allowed": sorted(MATERIALS)}
    if not (C["mount_type"]["ok"] and C["material"]["ok"]):
        (out / "report.json").write_text(json.dumps(rep, indent=1)); return rep
    mat = MATERIALS[matname]
    C["watertight_manifold"] = {"ok": bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0),
                                "watertight": bool(mesh.is_watertight), "winding_consistent": bool(mesh.is_winding_consistent), "faces": int(len(mesh.faces))}
    comps = mesh.split(only_watertight=False)
    C["single_body"] = {"ok": len(comps) == 1, "bodies": int(len(comps))}
    ext = mesh.extents; fits = all(a <= b + 1e-6 for a, b in zip(sorted(ext), sorted(BUILD_VOLUME_MM)))
    C["build_volume"] = {"ok": bool(fits), "extents_mm": np.round(ext, 2).tolist(), "limit_mm": list(BUILD_VOLUME_MM)}
    vol_mm3 = float(abs(mesh.volume)); mass = vol_mm3 * 1e-9 * mat["density_kg_m3"]
    C["mass"] = {"ok": mass <= MASS_LIMIT_KG[mount], "mass_kg": round(mass, 4), "limit_kg": MASS_LIMIT_KG[mount]}
    if C["watertight_manifold"]["ok"]:
        th = wall_thickness(mesh)
        thin = float(np.mean(th < MIN_WALL_MM)) if len(th) else 1.0
        C["min_wall"] = {"ok": bool(len(th) and thin <= 0.01), "p1_thickness_mm": round(float(np.percentile(th, 1)), 3) if len(th) else None,
                         "fraction_below_min": round(thin, 4), "min_wall_mm": MIN_WALL_MM}
        (lx, ly, lz) = MOUNT_PAD_MM[mount]; g = []
        for x in np.linspace(lx[0] + 0.3, lx[1] - 0.3, 5):
            for y in np.linspace(ly[0] + 0.3, ly[1] - 0.3, 5):
                for z in np.linspace(lz[0] + 0.3, lz[1] - 0.3, 3): g.append((x, y, z))
        inside = mesh.contains(np.array(g))
        C["mount_interface"] = {"ok": bool(inside.all()), "pad_box_mm": MOUNT_PAD_MM[mount], "pad_points_inside": f"{int(inside.sum())}/{len(g)}"}
    else:
        C["min_wall"] = {"ok": False, "reason": "not watertight"}; C["mount_interface"] = {"ok": False, "reason": "not watertight"}
    vmin = mesh.vertices.min(0)
    if mount == "finger_pair":
        C["half_space"] = {"ok": bool(vmin[1] >= -0.05 and vmin[2] >= -0.05), "rule": "finger geometry needs y >= 0 and z >= 0", "min_y_mm": round(float(vmin[1]), 3), "min_z_mm": round(float(vmin[2]), 3)}
    else:
        C["half_space"] = {"ok": bool(vmin[2] >= -0.05), "rule": "flange tool geometry needs z >= 0", "min_z_mm": round(float(vmin[2]), 3)}
    tcp = np.asarray(d.get("tcp_mm", [0, 0, float(mesh.vertices[:, 2].max())]), float)
    C["tcp"] = {"ok": bool(np.all(tcp >= mesh.bounds[0] - 5) and np.all(tcp <= mesh.bounds[1] + 5)), "tcp_mm": tcp.tolist()}
    vc = d.get("vacuum_cup")
    if vc is not None:
        okm = mount == "flange_tool"; cc = np.asarray(vc.get("center_mm", [0, 0, 0]), float); dia = float(vc.get("lip_diameter_mm", 0))
        ring = np.array([cc + 0.5 * dia * np.array([math.cos(a), math.sin(a), 0.0]) for a in np.linspace(0, 2 * math.pi, 24, endpoint=False)])
        _, dist, _ = trimesh.proximity.closest_point(mesh, ring) if len(ring) else (None, np.array([9e9]), None)
        on_surface = bool(np.max(dist) <= 0.6)
        lowest = bool(cc[2] >= mesh.vertices[:, 2].max() - 0.6)
        C["vacuum_cup"] = {"ok": bool(okm and 10 <= dia <= 80 and on_surface and lowest and matname == "TPU95A"), "lip_diameter_mm": dia,
                           "lip_on_surface_max_dist_mm": round(float(np.max(dist)), 3), "lip_is_lowest_point": lowest,
                           "rules": "flange_tool only; lip circle (normal +z) must lie on the part surface at its lowest z; diameter 10..80 mm; material TPU95A",
                           "holding_force_N": round(min(60.0, 60e3 * math.pi * (dia * 1e-3 / 2) ** 2), 1)}
    rep["ok"] = all(v.get("ok") for v in C.values())
    rep["properties"] = {"volume_cm3": round(vol_mm3 / 1000, 3), "mass_kg": round(mass, 4), "bbox_mm": np.round(mesh.bounds, 2).tolist(),
                         "com_mm": np.round(mesh.center_mass, 3).tolist(),
                         "inertia_kg_m2_about_com": np.round(mesh.moment_inertia * mat["density_kg_m3"] * 1e-15, 9).tolist(),
                         "material": matname, "mu_static": mat["mu_static"], "mu_dynamic": mat["mu_dynamic"],
                         "est_print_time_min": round(20 + vol_mm3 / 1000 * 4, 1)}
    if mount == "finger_pair":
        tip = float(mesh.vertices[:, 2].max())                  # a working point declared far above the tip does not make a long finger strong at its tip
        rep["properties"]["grip_force_limit_N_per_jaw"] = round(FINGER_FORCE_N * min(1.0, FINGER_FORCE_REF_LEVER_MM / max(tcp[2], tip - 20.0, 1.0)), 1)
        rep["properties"]["reach_below_carriage_mm"] = round(tip, 2)
    if not rep["ok"]:
        (out / "report.json").write_text(json.dumps(rep, indent=1)); render([(mesh, (0.9, 0.4, 0.35))], out / "render.png", f"{d.get('name','design')}: REJECTED"); return rep
    # ---------------- print: collision decomposition + USD
    most = 64 if vc else 256                                    # a suction cup's hollow does nothing: its seal is checked on the lip circle
    hulls = convex_decomp(mesh, most)
    hv = sum(abs(h.volume) for h in hulls)
    rep["collision"] = {"method": f"CoACD 1.0 (threshold 0.01, <= {most} hulls)", "hulls": len(hulls), "hull_volume_over_part_volume": round(hv / vol_mm3, 3)}
    try:
        far, at = into_cavities(mesh, hulls)
        rep["collision"].update(into_cavities_mm=round(far, 2), at_mm=None if at is None else np.round(at, 1).tolist())
    except Exception:
        pass                                                    # a number for the designer, not a check
    parts = {"Left": (mesh, hulls)} if mount == "finger_pair" else {"Tool": (mesh, hulls)}
    if mount == "finger_pair":
        M = np.diag([1.0, -1.0, 1.0, 1.0])
        mr = mesh.copy(); mr.apply_transform(M)   # trimesh flips the winding of reflections itself
        hr = []
        for h in hulls:
            h2 = h.copy(); h2.apply_transform(M); hr.append(h2)
        parts["Right"] = (mr, hr)
    for side, (m, _) in parts.items():
        m.export(out / f"part_{side.lower()}_mm.stl")
    write_usd(out, parts, d, mat)
    rep["outputs"] = {f.name: sha256(f) for f in sorted(out.iterdir()) if f.suffix in (".usda", ".stl")}
    render([(m, mat["color"] if matname == "PA12" else (0.45, 0.47, 0.52)) for m, _ in parts.values()], out / "render.png",
           f"{d.get('name','design')} · {mount} · {matname} · {mass*1000:.0f} g · printed")
    (out / "report.json").write_text(json.dumps(rep, indent=1))
    return rep


TEMPLATES = {
    "finger_pair": ('''"""Example: long slim finger (left finger, mm, finger frame). The right finger is mirrored by the printer."""
import manifold3d as m3d


def build():
    pad = m3d.Manifold.cube([18.0, 16.0, 6.0]).translate([-9.0, 0.0, 0.0])          # clamp block on the carriage
    blade = m3d.Manifold.cube([10.0, 6.0, 110.0]).translate([-5.0, 0.0, 4.0])      # gripping face on y = 0
    return pad + blade
''', {"name": "example_slim_finger", "mount": "finger_pair", "material": "PA12", "source": "design.py", "tcp_mm": [0.0, 0.0, 105.0]}),
    "flange_tool": ('''"""Example: vacuum cup on a stem (flange frame, mm). Lip circle at z = 80 mm, diameter 36 mm."""
import manifold3d as m3d


def build():
    adapter = m3d.Manifold.cube([40.0, 50.0, 8.0], center=True).translate([0.0, 0.0, 4.0])
    stem = m3d.Manifold.cylinder(66.0, 8.0, 8.0, 48).translate([0.0, 0.0, 6.0])
    cup = m3d.Manifold.cylinder(7.0, 11.0, 21.0, 64).translate([0.0, 0.0, 70.0])
    lip = m3d.Manifold.cylinder(3.0, 21.0, 21.0, 64).translate([0.0, 0.0, 77.0])     # straight 3 mm lip, no knife edge
    hollow = m3d.Manifold.cylinder(6.01, 6.0, 15.0, 64).translate([0.0, 0.0, 74.0])
    return adapter + stem + (cup + lip - hollow)
''', {"name": "example_cup", "mount": "flange_tool", "material": "TPU95A", "source": "design.py", "tcp_mm": [0.0, 0.0, 80.0],
      "vacuum_cup": {"center_mm": [0.0, 0.0, 80.0], "lip_diameter_mm": 36.0}}),
}


def main():
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check"); c.add_argument("design_dir"); c.add_argument("--out", required=True)
    t = sub.add_parser("template"); t.add_argument("mount", choices=sorted(TEMPLATES)); t.add_argument("dir")
    a = ap.parse_args()
    if a.cmd == "template":
        dd = Path(a.dir); dd.mkdir(parents=True, exist_ok=True)
        src, js = TEMPLATES[a.mount]; (dd / "design.py").write_text(src); (dd / "design.json").write_text(json.dumps(js, indent=1)); print("wrote", dd); return
    r = check(a.design_dir, a.out)
    print(json.dumps({"ok": r["ok"], "error": r.get("error"), "failed": [k for k, v in r.get("checks", {}).items() if not v.get("ok")],
                      "mass_kg": r.get("properties", {}).get("mass_kg"), "hulls": r.get("collision", {}).get("hulls")}))
    sys.exit(0 if r["ok"] else 1)


if __name__ == "__main__":
    main()
