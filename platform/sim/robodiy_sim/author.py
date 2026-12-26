"""Shared USD authoring helpers:
Author (materials, meshes, colliders), the black-box tool station, rigid-body helper, the closed-set tool library
on the native Franka hand/finger links, the black-box tool state switch and printed-tool mounting.
Coordinates: metres, Z up. A task's scene module (environment/sim/task/scene.py) uses them as `S`."""
from __future__ import annotations
import json, math, os as _os
from robodiy_sim import paths as _paths
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, UsdLux

ROOT = "/World/Cell"
ISAAC_ROOT = _paths.NVIDIA + "/Assets/Isaac/5.1/Isaac"      # NVIDIA Isaac Sim 5.1 content (mirrored in the image)
SKIES = _paths.NVIDIA + "/Assets/Skies"                     # NVIDIA sky HDRIs (mirrored in the image)
TEX = _paths.TEXTURES                                       # CC0 Poly Haven / ambientCG textures
GENERATED = _paths.GENERATED                                # procedural backdrop images (pegboard, wall paint, ...)

# ----------------------------------------------------------------------------------------------
# Small authoring helpers
# ----------------------------------------------------------------------------------------------
def _san(path):
    """Make every path component a valid USD identifier (no '-', '.', '+')."""
    parts = path.split("/")
    out = []
    for c in parts:
        c = c.replace("-", "m").replace(".", "p").replace("+", "P")
        if c and c[0].isdigit():
            c = "n" + c
        out.append(c)
    return "/".join(out)


class Author:
    def __init__(self, stage):
        self.stage = stage
        self.mats = {}
        self.pmats = {}
        UsdGeom.Xform.Define(stage, ROOT)
        UsdGeom.Xform.Define(stage, ROOT + "/Looks")

    # ---- materials
    def mat(self, name, color, rough=.5, metal=0., emissive=None, opacity=None):
        if name in self.mats:
            return self.mats[name]
        p = ROOT + "/Looks/" + name
        m = UsdShade.Material.Define(self.stage, p)
        sh = UsdShade.Shader.Define(self.stage, p + "/Surface"); sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
        if emissive is not None:
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
        if opacity is not None:
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        self.mats[name] = m
        return m

    def texmat(self, name, folder, slug, color=(1, 1, 1), uv=(1, 1), rough=None, metal=None, has_metal=True):
        if name in self.mats:
            return self.mats[name]
        from robodiy_sim import render_quality as rq
        d = f"{TEX}/{folder}"
        kw = dict(albedo=f"{d}/{slug}_Color.jpg", roughness=f"{d}/{slug}_Roughness.jpg", normal=f"{d}/{slug}_NormalGL.jpg", color=color, uv_scale=uv)
        if has_metal:
            kw["metallic"] = f"{d}/{slug}_Metalness.jpg"
        m, _ = rq.create_textured_pbr(self.stage, ROOT + "/Looks/" + name, **kw)
        self.mats[name] = m
        return m

    def pmat(self, name, mu_s, mu_d, combine=None):
        if name in self.pmats:
            return self.pmats[name]
        p = ROOT + "/Looks/Phys_" + name
        m = UsdShade.Material.Define(self.stage, p)
        api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
        api.CreateStaticFrictionAttr(mu_s); api.CreateDynamicFrictionAttr(mu_d); api.CreateRestitutionAttr(0.)
        px = PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim())
        if combine:
            px.CreateFrictionCombineModeAttr(combine)
        px.CreateRestitutionCombineModeAttr("min")
        self.pmats[name] = m
        return m

    # ---- geometry
    def xform(self, path, t=(0, 0, 0), rz=0.):
        x = UsdGeom.Xform.Define(self.stage, _san(path))
        api = UsdGeom.XformCommonAPI(x)
        api.SetTranslate(Gf.Vec3d(*map(float, t)))
        if rz:
            api.SetRotate(Gf.Vec3f(0, 0, float(rz)))
        return x

    def mesh(self, path, points, faces, mat=None, uv_tile=1.0, double=False):
        m = UsdGeom.Mesh.Define(self.stage, _san(path))
        verts, idx, counts, uv = [], [], [], []
        for face in faces:
            f = [np.asarray(points[i], float) for i in face]
            n = np.cross(f[1] - f[0], f[2] - f[0]); n /= max(1e-12, np.linalg.norm(n))
            drop = int(np.argmax(np.abs(n))); ax = [i for i in range(3) if i != drop]
            s = len(verts); verts.extend(f); counts.append(len(f)); idx.extend(range(s, s + len(f)))
            uv.extend([(float(v[ax[0]]) / uv_tile, float(v[ax[1]]) / uv_tile) for v in f])
        m.CreatePointsAttr([Gf.Vec3f(*v) for v in verts]); m.CreateFaceVertexCountsAttr(counts); m.CreateFaceVertexIndicesAttr(idx)
        m.CreateSubdivisionSchemeAttr("none")
        if double:
            m.CreateDoubleSidedAttr(True)
        UsdGeom.PrimvarsAPI(m.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set([Gf.Vec2f(*x) for x in uv])
        if mat is not None:
            UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
        return m.GetPrim()

    def box(self, path, center, size, mat, bevel=.002, uv_tile=1.0):
        """Bevelled box mesh (visual)."""
        h = np.array(size, float) / 2; b = min(float(bevel), float(min(h)) * .45)
        pts, faces = [], []
        def add(poly):
            arr = np.array(poly); n = np.cross(arr[1] - arr[0], arr[2] - arr[0])
            if np.dot(n, arr.mean(axis=0)) < 0: poly = list(reversed(poly))
            s = len(pts); pts.extend(poly); faces.append(list(range(s, s + len(poly))))
        for axis in range(3):
            o = [i for i in range(3) if i != axis]
            for sg in [-1, 1]:
                poly = []
                for a, c in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
                    p = np.zeros(3); p[axis] = sg * h[axis]; p[o[0]] = a * (h[o[0]] - b); p[o[1]] = c * (h[o[1]] - b); poly.append(p)
                add(poly)
        if b > 1e-6:
            for i, jj in [(0, 1), (0, 2), (1, 2)]:
                k = 3 - i - jj
                for a in [-1, 1]:
                    for c in [-1, 1]:
                        poly = []
                        for edge, end in [(0, -1), (1, -1), (1, 1), (0, 1)]:
                            p = np.zeros(3); p[i] = a * (h[i] - (b if edge else 0)); p[jj] = c * (h[jj] - (0 if edge else b)); p[k] = end * (h[k] - b); poly.append(p)
                        add(poly)
            for a in [-1, 1]:
                for c in [-1, 1]:
                    for e in [-1, 1]:
                        sg = np.array([a, c, e]); add([sg * (h - np.array([0, b, b])), sg * (h - np.array([b, 0, b])), sg * (h - np.array([b, b, 0]))])
        pts = [np.asarray(p) + np.asarray(center, float) for p in pts]
        return self.mesh(path, pts, faces, mat, uv_tile)

    def prism(self, path, center, radius, height, mat, n=24, axis="Z", r_top=None):
        """n-gon prism/frustum mesh (cylinders, hex bodies, cones)."""
        r_top = radius if r_top is None else r_top
        pts, faces = [], []
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append([radius * math.cos(a), radius * math.sin(a), -height / 2])
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append([r_top * math.cos(a), r_top * math.sin(a), height / 2])
        for k in range(n):
            q = (k + 1) % n
            faces.append([k, q, n + q, n + k])
        faces.append(list(range(n - 1, -1, -1)))
        faces.append(list(range(n, 2 * n)))
        P = np.array(pts)
        if axis == "X": P = P[:, [2, 0, 1]]
        elif axis == "Y": P = P[:, [1, 2, 0]]
        P = P + np.asarray(center, float)
        return self.mesh(path, P.tolist(), faces, mat)

    def hull(self, path, points, mat=None):
        """Convex mesh from a point list (used for tapered tool blades); faces from scipy hull."""
        from scipy.spatial import ConvexHull
        P = np.asarray(points, float); h = ConvexHull(P)
        faces = []
        c = P.mean(axis=0)
        for s in h.simplices:
            a, b, d = P[s]
            if np.dot(np.cross(b - a, d - a), a - c) < 0: s = [s[0], s[2], s[1]]
            faces.append(list(s))
        return self.mesh(path, P.tolist(), faces, mat)

    def chamfered_bar(self, path, lo, hi, axis, sign, c, at_top=True, mat=None):
        """Convex box [lo,hi] whose edge between the face (axis, sign) and the top (or bottom) face is cut
        by a 45-degree chamfer of size c. Returns the hull mesh prim (collider-ready)."""
        lo = np.asarray(lo, float); hi = np.asarray(hi, float)
        face = hi[axis] if sign > 0 else lo[axis]; zc = hi[2] if at_top else lo[2]
        pts = []
        for x in (lo[0], hi[0]):
            for y in (lo[1], hi[1]):
                for z in (lo[2], hi[2]):
                    P = np.array([x, y, z])
                    if abs(P[axis] - face) < 1e-12 and abs(z - zc) < 1e-12:
                        Q1 = P.copy(); Q1[2] = zc - c if at_top else zc + c
                        Q2 = P.copy(); Q2[axis] = face - sign * c
                        pts += [Q1.tolist(), Q2.tolist()]
                    else:
                        pts.append(P.tolist())
        return self.hull(path, pts, mat)

    def curve(self, path, points, width, mat):
        c = UsdGeom.BasisCurves.Define(self.stage, _san(path))
        c.CreateTypeAttr("linear"); c.CreateWrapAttr("nonperiodic"); c.CreateCurveVertexCountsAttr([len(points)])
        c.CreatePointsAttr([Gf.Vec3f(*v) for v in points]); c.CreateWidthsAttr([width]); c.SetWidthsInterpolation("constant")
        UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
        return c.GetPrim()

    def collider_box(self, path, center, size, pmat=None, offset=.001):
        """Exact PhysX box shape, invisible (the visual mesh is separate)."""
        cb = UsdGeom.Cube.Define(self.stage, _san(path)); cb.CreateSizeAttr(1.0)
        api = UsdGeom.XformCommonAPI(cb); api.SetTranslate(Gf.Vec3d(*map(float, center))); api.SetScale(Gf.Vec3f(*map(float, size)))
        self.make_collider(cb.GetPrim(), pmat, offset)
        UsdGeom.Imageable(cb).MakeInvisible()
        return cb.GetPrim()

    def make_collider(self, prim, pmat=None, offset=.001, convex=True):
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
        if convex and prim.IsA(UsdGeom.Mesh):
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
        px = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        px.CreateContactOffsetAttr(offset); px.CreateRestOffsetAttr(0.0)
        if pmat is not None:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(pmat, bindingStrength=UsdShade.Tokens.weakerThanDescendants, materialPurpose="physics")


def add_station(A, spec, floor_z=0.0, base_color=(.30, .31, .32), stripe=None, cabinet=False):
    """Black-box tool service station. Walls are real colliders; inside is empty.
    Styles: pedestal or a closed cabinet base (cabinet=True); optional coloured rim stripe."""
    s = spec["station"]; P = ROOT + "/ToolStation"
    cx, cy = s["center_xy"]; top = s["top_z"]; depth = s["depth"]
    ox, oy = s["opening"]; wall = 0.02
    outer = (ox + 2 * wall, oy + 2 * wall)
    black = A.mat("StationBlack", (.012, .012, .014), .5)
    gray = A.mat("StationPedestal", base_color, .55, .3)
    brush = A.mat("BrushSeal", (.005, .005, .006), .9)
    pm = A.pmat("station", .5, .4)
    bot = top - depth
    if stripe is not None:
        sm = A.mat("StationStripe", stripe, .45)
        A.box(P + "/RimStripeA", (cx, cy - oy / 2 - wall / 2, top + 0.001), (outer[0], wall + 0.002, 0.002), sm, .0005)
        A.box(P + "/RimStripeB", (cx, cy + oy / 2 + wall / 2, top + 0.001), (outer[0], wall + 0.002, 0.002), sm, .0005)
    if cabinet:
        h = bot - 0.02 - floor_z
        A.box(P + "/Cabinet", (cx, cy, floor_z + h / 2), (outer[0] + 0.06, outer[1] + 0.06, h), gray, .006)
        A.box(P + "/Plinth", (cx, cy, floor_z + 0.03), (outer[0] + 0.04, outer[1] + 0.04, 0.06), black, .003)
        A.box(P + "/Plate", (cx + outer[0] / 2 + 0.031, cy, bot - 0.12), (0.002, 0.12, 0.06), A.mat("StationPlate", (.75, .76, .74), .4, .6), .0006)
        for n, (c, sz) in {"WallXn": ((cx - ox / 2 - wall / 2, cy, top - depth / 2), (wall, outer[1], depth)),
                           "WallXp": ((cx + ox / 2 + wall / 2, cy, top - depth / 2), (wall, outer[1], depth)),
                           "WallYn": ((cx, cy - oy / 2 - wall / 2, top - depth / 2), (ox, wall, depth)),
                           "WallYp": ((cx, cy + oy / 2 + wall / 2, top - depth / 2), (ox, wall, depth)),
                           "Bottom": ((cx, cy, bot - 0.01), (outer[0], outer[1], 0.02))}.items():
            A.box(P + "/" + n, c, sz, black, .004)
            A.collider_box(P + "/" + n + "_col", c, sz, pm)
        for sgn in [-1, 1]:
            A.box(P + f"/Brush_{sgn}", (cx, cy + sgn * (oy / 2 - 0.006), top - 0.004), (ox - 0.01, 0.012, 0.008), brush, .002)
        A.collider_box(P + "/Cabinet_col", (cx, cy, floor_z + h / 2), (outer[0] + 0.06, outer[1] + 0.06, h), pm)
        return {"station_root": P, "interior_bottom_z": bot, "top_z": top, "style": "cabinet"}
    # 4 walls + bottom as boxes (visual + collider)
    parts = {
        "WallXn": ((cx - ox / 2 - wall / 2, cy, top - depth / 2), (wall, outer[1], depth)),
        "WallXp": ((cx + ox / 2 + wall / 2, cy, top - depth / 2), (wall, outer[1], depth)),
        "WallYn": ((cx, cy - oy / 2 - wall / 2, top - depth / 2), (ox, wall, depth)),
        "WallYp": ((cx, cy + oy / 2 + wall / 2, top - depth / 2), (ox, wall, depth)),
        "Bottom": ((cx, cy, bot - 0.01), (outer[0], outer[1], 0.02)),
    }
    for n, (c, sz) in parts.items():
        A.box(P + "/" + n, c, sz, black, .004)
        A.collider_box(P + "/" + n + "_col", c, sz, pm)
    # brush seal strips at the opening (visual only)
    for sgn in [-1, 1]:
        A.box(P + f"/Brush_{sgn}", (cx, cy + sgn * (oy / 2 - 0.006), top - 0.004), (ox - 0.01, 0.012, 0.008), brush, .002)
    # pedestal from the floor
    A.box(P + "/Column", (cx, cy, floor_z + (bot - 0.02 - floor_z) / 2), (0.08, 0.08, bot - 0.02 - floor_z), gray, .004)
    A.box(P + "/Foot", (cx, cy, floor_z + 0.008), (0.36, 0.30, 0.016), gray, .004)
    A.box(P + "/Collar", (cx, cy, bot - 0.035), (0.16, 0.12, 0.03), gray, .004)
    return {"station_root": P, "interior_bottom_z": bot, "top_z": top, "style": "pedestal"}


def add_rect_lights(A, rects, target, dome=None):
    """rects: [(name, pos, (w, h), intensity, kelvin)], aimed at target. dome: (hdri_path, intensity, rot_z_deg)."""
    st = A.stage; rec = []
    if dome is not None:
        d = UsdLux.DomeLight.Define(st, "/World/Lighting/Env")
        d.CreateTextureFileAttr(Sdf.AssetPath(str(dome[0]))); d.CreateTextureFormatAttr("latlong"); d.CreateIntensityAttr(float(dome[1]))
        UsdGeom.XformCommonAPI(d.GetPrim()).SetRotate(Gf.Vec3f(0., 0., float(dome[2])))
    for name, pos, size, inten, temp in rects:
        r = UsdLux.RectLight.Define(st, "/World/Lighting/" + name)
        r.CreateWidthAttr(size[0]); r.CreateHeightAttr(size[1]); r.CreateIntensityAttr(inten); r.CreateNormalizeAttr(True)
        r.CreateEnableColorTemperatureAttr(True); r.CreateColorTemperatureAttr(temp)
        tg = target if len(rects[0]) == 5 else target
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*pos), Gf.Vec3d(*tg), Gf.Vec3d(0., 0., 1.))
        xf = UsdGeom.Xformable(r.GetPrim()); xf.ClearXformOpOrder(); xf.AddTransformOp().Set(view.GetInverse())
        rec.append({"name": name, "pos": pos, "size": size, "intensity": inten, "K": temp})
    return {"dome": [str(dome[0]), dome[1], dome[2]] if dome else None, "rects": rec}


def add_sphere_light(A, name, pos, radius, intensity, kelvin):
    s = UsdLux.SphereLight.Define(A.stage, "/World/Lighting/" + name)
    s.CreateRadiusAttr(radius); s.CreateIntensityAttr(intensity); s.CreateEnableColorTemperatureAttr(True); s.CreateColorTemperatureAttr(kelvin)
    UsdGeom.XformCommonAPI(s.GetPrim()).SetTranslate(Gf.Vec3d(*pos))
    return {"name": name, "pos": pos, "radius": radius, "intensity": intensity, "K": kelvin}


def ring_colliders(A, path, center, r_in, r_out, z0, z1, pmat, n=32, skip=None, visual_mat=None, phase=0.0):
    """Static ring (bore wall) as n convex trapezoid prisms with the inner faces tangent to radius r_in.
    skip(angle_deg) -> True drops a segment (e.g. a window). Returns the collider prims."""
    cx, cy = center[0], center[1]; out = []
    half = math.pi / n
    ri = r_in / math.cos(half) if False else r_in    # inner face distance = r_in (flat faces tangent to the bore)
    for k in range(n):
        a = 2 * math.pi * k / n + math.radians(phase)
        if skip is not None and skip(math.degrees(a) % 360.0):
            continue
        pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            rin = r_in / math.cos(half)
            for rr in (rin, r_out):
                for z in (z0, z1):
                    pts.append([cx + rr * c, cy + rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, visual_mat)
        A.make_collider(h, pmat, .0005)
        if visual_mat is None:
            UsdGeom.Imageable(h).MakeInvisible()
        out.append(h)
    return out

def _rigid(A, path, xy_z, yaw_deg, mass):
    x = A.xform(path, xy_z, yaw_deg)
    prim = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass))
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    rb.CreateSolverPositionIterationCountAttr(32); rb.CreateSolverVelocityIterationCountAttr(8)
    rb.CreateSleepThresholdAttr(0.0)
    rb.CreateMaxDepenetrationVelocityAttr(0.5)
    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
    return prim


def rigid(A, path, xyz, yaw_deg, mass):
    """A dynamic rigid body (a workpiece, or a moving link of a declared mechanism) at xyz, turned yaw_deg about z, with
    contact reporting on. Add its colliders under it (A.hull + A.make_collider, S.ring_colliders, ...)."""
    return _rigid(A, path, xyz, yaw_deg, mass)

# ----------------------------------------------------------------------------------------------
# Tool library geometry (mounted on the native Franka hand / finger bodies; toggled by the
# black-box service). Finger-local frame: inner pad face at y=0, finger extends to +y (left)
# or -y (right); z points from the finger carriage (hand z=0.0584) toward the tip.
# ----------------------------------------------------------------------------------------------
FINGER_BASE_Z = 0.0584
TOOLS_PUBLIC_TCP = {  # hand-frame z of the tool's working point (grasp centre / cup lip / tip)
    "T00": 0.1034, "T42": 0.170, "T31": 0.110, "T64": 0.110, "T17": 0.110, "T23": 0.294, "T56": 0.424, "T78": 0.1064, "T85": 0.174,
}
TOOLS_TCP_XY = {}  # hand-frame x, y of a printed flange tool's working point (its design's tcp_mm); on the axis otherwise


def add_tools(A, robot_root):
    st = A.stage
    alu = A.mat("ToolAlu", (.55, .57, .6), .3, .9)
    steel = A.mat("ToolSteel", (.42, .44, .47), .22, 1.)
    rubber = A.mat("ToolRubber", (.025, .025, .03), .75)
    nitrile = A.mat("NitrilePad", (.05, .09, .2), .8)
    blue = A.mat("ToolBlueHose", (.03, .18, .32), .4)
    anod = A.mat("AnodizedRed", (.45, .06, .05), .35, .6)
    groups = {}
    hand = robot_root + "/panda_hand"
    fingers = {"left": robot_root + "/panda_leftfinger", "right": robot_root + "/panda_rightfinger"}

    def pm(name, mu):
        return A.pmat("tool_" + name, mu, mu * 0.9, "min")

    def coll(prim, tool, mu):
        A.make_collider(prim, pm(tool, mu), .0008)
        groups[tool]["colliders"].append(str(prim.GetPath()))

    # native stock fingers: make their subtrees editable and bind the pad material
    groups["T00"] = {"roots": [], "colliders": []}
    for side, f in fingers.items():
        for child in ["visuals", "collisions"]:
            p = st.GetPrimAtPath(f + "/" + child)
            p.SetInstanceable(False)
            groups["T00"]["roots"].append(str(p.GetPath()))
        for p in Usd.PrimRange(st.GetPrimAtPath(f + "/collisions")):
            if p.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(p).Bind(pm("T00", 0.5), materialPurpose="physics")
                px = PhysxSchema.PhysxCollisionAPI.Apply(p); px.CreateContactOffsetAttr(.0008); px.CreateRestOffsetAttr(0.)
                groups["T00"]["colliders"].append(str(p.GetPath()))
    # finger-mounted tools ---------------------------------------------------------------
    def finger_tool(tid, build):
        groups[tid] = {"roots": [], "colliders": []}
        for side, f in fingers.items():
            s = 1.0 if side == "left" else -1.0
            root = f + "/Tool_" + tid
            UsdGeom.Xform.Define(st, root)
            groups[tid]["roots"].append(root)
            build(root, s, tid)

    def long_narrow(root, s, tid):  # 120 mm long, 8 mm wide x 6 mm thick tips, hardened tips
        A.box(root + "/Clamp", (0, s * 0.011, 0.010), (0.022, 0.022, 0.020), alu, .002)
        blade = []
        for z, wx, ty in [(0.018, 0.016, 0.009), (0.120, 0.008, 0.006)]:
            for xx in [-wx / 2, wx / 2]:
                for yy in [0.0, s * ty]:
                    blade.append([xx, yy, z])
        b = A.hull(root + "/Blade", blade, steel); coll(b, tid, 0.25)
        A.box(root + "/TipMark", (0, s * 0.0061, 0.110), (0.0081, 0.0003, 0.02), anod, .0001)
    finger_tool("T42", long_narrow)

    def wide(rubber_pads):
        def build(root, s, tid):  # jaw offset 40 mm outward: opening 80..160 mm, pads 50 long x 30 high, reach 125 below flange
            A.box(root + "/Bracket", (0, s * 0.024, 0.010), (0.024, 0.048, 0.016), alu, .002)
            A.box(root + "/Drop", (0, s * 0.046, 0.035), (0.020, 0.010, 0.050), alu, .002)
            pad = A.box(root + "/Pad", (0, s * 0.040 + s * 0.003, 0.0666 - 0.015 + 0.0), (0.050, 0.006, 0.030), nitrile if rubber_pads else alu, .001)
            coll(pad, tid, 1.0 if rubber_pads else 0.25)
            dr = A.box(root + "/DropCol", (0, s * 0.046, 0.035), (0.020, 0.010, 0.050), alu, .002)
            coll(dr, tid, 0.25)
        return build
    finger_tool("T64", wide(False))
    finger_tool("T17", wide(True))

    def pins3(root, s, tid):  # 2 pins on the left carriage, 1 on the right; expansion by the finger stroke
        A.box(root + "/adapter", (0, s * 0.004, 0.009), (0.018, 0.010, 0.018), alu, .0008)
        pins = [(-0.004, s * 0.002), (0.004, s * 0.002)] if s > 0 else [(0.0, s * 0.003)]
        for i, (px, py) in enumerate(pins):
            p = A.prism(root + f"/Pin{i}", (px, py, 0.018 + 0.015), 0.002, 0.030, steel, 16); coll(p, tid, 0.4)
    finger_tool("T78", pins3)

    # hand-mounted (rigid) tools -----------------------------------------------------------
    def hand_tool(tid, build):
        root = hand + "/Tool_" + tid
        UsdGeom.Xform.Define(st, root)
        groups[tid] = {"roots": [root], "colliders": []}
        build(root, tid)

    def suction(root, tid):  # bellows cup, lip 110 mm below the flange
        A.box(root + "/adapter", (0, 0, 0.064), (0.040, 0.060, 0.012), alu, .002)
        A.box(root + "/Ejector", (0, 0, 0.078), (0.030, 0.044, 0.018), blue, .002)
        A.prism(root + "/Stem", (0, 0, 0.093), 0.007, 0.014, steel, 20)
        A.prism(root + "/BellowsTop", (0, 0, 0.1015), 0.012, 0.004, rubber, 24, r_top=0.014)
        A.prism(root + "/Bellows1", (0, 0, 0.1045), 0.016, 0.002, rubber, 24, r_top=0.012)
        cup = A.prism(root + "/Lip", (0, 0, 0.1075), 0.016, 0.005, rubber, 32, r_top=0.020)
        coll(cup, tid, 0.8)
        st_ = A.prism(root + "/StemCol", (0, 0, 0.085), 0.008, 0.03, steel, 12); UsdGeom.Imageable(st_).MakeInvisible(); coll(st_, tid, 0.5)
        A.curve(root + "/Hose", [(0.0, 0.022, 0.08), (0.0, 0.045, 0.07), (0.0, 0.07, 0.03), (0.01, 0.08, -0.02)], 0.006, blue)
    hand_tool("T31", suction)

    def spatula(root, tid):  # 180 wide, 220 long blade along the hand z axis, 2 mm edge
        A.box(root + "/adapter", (0, 0, 0.066), (0.040, 0.060, 0.016), alu, .002)
        pts = []
        for z, t in [(0.074, 0.004), (0.074 + 0.220, 0.002)]:
            for xx in [-0.09, 0.09]:
                for yy in [-t / 2, t / 2]:
                    pts.append([xx, yy, z])
        b = A.hull(root + "/Blade", pts, steel); coll(b, tid, 0.3)
    hand_tool("T23", spatula)

    def rake(root, tid):  # 350 mm shaft 12x12 + 80 mm hook 15 mm tall, head 90 wide
        A.box(root + "/adapter", (0, 0, 0.066), (0.030, 0.030, 0.016), alu, .002)
        sh = A.box(root + "/Shaft", (0, 0, 0.074 + 0.175), (0.012, 0.012, 0.350), alu, .002); coll(sh, tid, 0.4)
        hk = A.box(root + "/Hook", (0.040, 0, 0.074 + 0.350 - 0.0075), (0.080, 0.090, 0.015), alu, .002); coll(hk, tid, 0.4)
    hand_tool("T56", rake)

    def probe(root, tid):
        A.box(root + "/adapter", (0, 0, 0.066), (0.024, 0.024, 0.016), alu, .002)
        p = A.prism(root + "/Rod", (0, 0, 0.074 + 0.050), 0.002, 0.100, steel, 16); coll(p, tid, 0.3)
    hand_tool("T85", probe)

    # contact reports on the tool carriers
    for p in [hand, fingers["left"], fingers["right"]]:
        PhysxSchema.PhysxContactReportAPI.Apply(st.GetPrimAtPath(p)).CreateThresholdAttr(0.0)
    return groups


def set_tool_state(stage, groups, active):
    """Black-box service: enable exactly one tool's visuals+colliders (called only inside the station)."""
    for tid, g in groups.items():
        on = tid == active
        for r in g["roots"]:
            UsdGeom.Imageable(stage.GetPrimAtPath(r)).MakeVisible() if on else UsdGeom.Imageable(stage.GetPrimAtPath(r)).MakeInvisible()
        for c in g["colliders"]:
            UsdPhysics.CollisionAPI(stage.GetPrimAtPath(c)).GetCollisionEnabledAttr().Set(bool(on))
    # invisible collider helper prims stay invisible even when their tool is active
    for tid, g in groups.items():
        for c in g["colliders"]:
            if c.endswith("Col"):
                UsdGeom.Imageable(stage.GetPrimAtPath(c)).MakeInvisible()


# ----------------------------------------------------------------------------------------------
# Printed tools (shared/printer output) -> tool groups on the native Franka bodies
# ----------------------------------------------------------------------------------------------
FLANGE_TOOL_Z = 0.066       # hand-frame z of the hand's lower face (printer flange-tool frame origin)


EXACT_HULLS = True      # build_world (build.py, og_backend.py) sets it: False for a task that was synced before platform 0.5.0


def synced_for(task):
    """The platform version that the task was synced for, as a tuple: earlier tasks keep the behaviour of theirs."""
    from pathlib import Path as _P
    cfg = _P(getattr(task, "__file__", None) or "").parent / "robodiy.json"; ver = json.loads(cfg.read_text()).get("platform") if cfg.is_file() else None
    return tuple(int(x) for x in (ver or "0").split("."))


def exact_hull(mesh):
    """PhysX builds a convex hull with a tolerance of 0.0007 in the units of its points. In metres that is 0.7 mm: a thinner
    hull became up to 0.7 mm thicker, a round one lost corners (of a printed socket, 13.8 mm across its flats, 12.6 mm were
    left). The same points in millimetres under a scale of 0.001 give the hull as it is written. mesh: what A.hull returns, or a UsdGeom.Mesh."""
    mesh = UsdGeom.Mesh(mesh.GetPrim()); pts = mesh.GetPointsAttr(); pts.Set([Gf.Vec3f(1000 * v[0], 1000 * v[1], 1000 * v[2]) for v in pts.Get()])
    s = mesh.GetPrim().GetAttribute("xformOp:scale")
    if s and s.HasAuthoredValue(): s.Set(s.Get() * .001)
    else: mesh.AddScaleOp().Set(Gf.Vec3f(.001, .001, .001))


def fewer_corners(points, most=62, one_face=30):
    """(points, triangles) of the convex hull of `points` with few enough corners and faces for PhysX, all corners its own:
    it takes 64 corners, 64 faces and 32 corners in a face, and pushes the faces of a hull with more outwards."""
    from scipy.spatial import ConvexHull

    def faces(h):                                                # the corners of each flat face
        F = {}
        for t, e in zip(h.simplices, h.equations): F.setdefault(tuple(np.round(e * (1, 1, 1, 100), 3) + 0.0), set()).update(int(i) for i in t)
        return F
    P = np.unique(np.asarray(points, float), axis=0); V = P[ConvexHull(P).vertices]; h = ConvexHull(V); F = faces(h); drop = set()
    for e, idx in F.items():
        if len(idx) > one_face:                                  # a round face loses the corners that stand out least, one after the other
            idx = sorted(idx); n = np.array(e[:3]); n = n * np.sign(n[np.abs(n).argmax()]); u = np.eye(3)[np.abs(n).argmin()]; u = u - n * (u @ n)
            q = V[idx] - V[idx].mean(axis=0); q = np.c_[q @ u, q @ np.cross(n, u)]; loop = [int(k) for k in ConvexHull(q).vertices]
            k = min(range(len(loop)), key=lambda k: round(float(np.arctan2(q[loop[k], 1], q[loop[k], 0])), 5)); loop = loop[k:] + loop[:k]; drop |= set(idx) - {idx[k] for k in loop}

            def out(k):                                          # how far a corner stands out over the line between its neighbours
                a, b, c = q[loop[k - 1]], q[loop[k]], q[loop[(k + 1) % len(loop)]]; d = c - a
                return round(abs(d[0] * (b - a)[1] - d[1] * (b - a)[0]) / max(1e-9, float(np.hypot(*d))), 7)
            while len(loop) > one_face: k = min(range(len(loop)), key=out); drop.add(idx[loop.pop(k)])
    if drop: V = V[[i for i in range(len(V)) if i not in drop]]; h = ConvexHull(V); F = faces(h)
    if len(V) > most or len(F) > most or max(map(len, F.values())) > one_face + 1:
        D = np.array([d for d in np.ndindex(3, 3, 3) if d != (1, 1, 1)]) - 1.0       # the corners that lie farthest out, one after the other
        keep = sorted({int((V @ d).argmax()) for d in D}); h = ConvexHull(V[keep]); full = False
        while len(keep) < most and not full:
            far = (h.equations[:, :3] @ V.T + h.equations[:, 3:]).max(axis=0); full = True
            for k in np.argsort(-far)[:12]:
                if far[k] < 1e-6: break
                g = ConvexHull(V[keep + [int(k)]]); G = faces(g)
                if len(G) <= most and max(map(len, G.values())) <= one_face + 1: keep.append(int(k)); h = g; full = False; break
        V = V[keep]
    return V, [list(t) if np.dot(np.cross(V[t[1]] - V[t[0]], V[t[2]] - V[t[0]]), e[:3]) > 0 else [t[0], t[2], t[1]] for t, e in zip(h.simplices, h.equations)]


def inset(pieces, rest=.0002, loss=.00015):
    """[(points, e)] for the convex pieces of a printed tool (m): each piece drawn smaller by e on the tool's surface, not where it lies against other pieces.
    With a rest offset of e the collider is felt where the tool is drawn, without a groove between two pieces and with edges as round as e. The simulator then
    finds a contact by the distance of two bodies and not by how far one is in the other: from a shallow overlap of narrow pieces it often took the wrong
    side to push to, and the tool was thrown off. e: `rest`; less for a thin piece and at a sharp edge, which gives way by no more than `loss`."""
    from scipy.spatial import ConvexHull, HalfspaceIntersection
    P = []
    for V in pieces:                                              # the corners of each piece (mm) and its flat faces: [plane, corners]
        V = 1000 * np.asarray(V, float); h = ConvexHull(V); F = {}
        for t, q in zip(h.simplices, h.equations): F.setdefault(tuple(np.round(q * (1, 1, 1, .1), 3) + 0.0), (q, set()))[1].update(map(int, t))
        P.append((V[h.vertices], [(q, V[sorted(i)], i) for q, i in F.values()]))
    A = [np.array([f[0] for f in F]) for _, F in P]; box = [(V.min(axis=0) - .1, V.max(axis=0) + .1) for V, _ in P]; out = []

    def inside(i, q, C):                                          # a face that lies against other pieces all over
        m = C.mean(axis=0); S = np.vstack([m, m + .5 * (C - m), m + .95 * (C - m)]); S = np.vstack([S + .05 * q[:3], S + 1000 * rest * q[:3]]); ok = np.zeros(len(S), bool)
        for j, (lo, hi) in enumerate(box):
            if j != i and (S.max(axis=0) > lo).all() and (S.min(axis=0) < hi).all(): ok |= (A[j][:, :3] @ S.T + A[j][:, 3:] <= .02).all(axis=0)
        return ok.all()
    for i, (V, F) in enumerate(P):
        free = [f for f in F if not inside(i, f[0], f[1])]; e = 1000 * rest
        if not free: out.append((V / 1000, 0.0)); continue
        N = np.array([f[0][:3] for f in free]); e = min(e, float(np.ptp(V @ N.T, axis=0).min()) / 5)
        for a in range(len(free)):
            for b in range(a):
                if len(free[a][2] & free[b][2]) > 1:              # an edge of the tool: a sharp one would draw back by e (1 / sin(half its angle) - 1)
                    s = float(np.sqrt(max(1e-6, (1 + N[a] @ N[b]) / 2))); e = min(e, 1000 * loss / max(1e-9, 1 / s - 1))
        g = np.array([any(f[0] is x[0] for x in free) for f in F], float); mid = V.mean(axis=0); W = None
        for _ in range(8):
            H = np.c_[A[i][:, :3], A[i][:, 3] + e * g]
            if (H[:, :3] @ mid + H[:, 3]).max() < -1e-3:
                try: W = np.unique(np.round(HalfspaceIntersection(H, mid).intersections, 5), axis=0); W = W[ConvexHull(W).vertices]; break
                except Exception: pass
            e *= .5
        out.append((W / 1000, e / 1000) if W is not None else (V / 1000, 0.0))
    return out


def exact_thin_hulls(stage, root=ROOT, thin=.001):
    """The convex colliders of a scene that are thinner than a millimetre keep their thickness as well (see exact_hull)."""
    from scipy.spatial import ConvexHull
    n = 0
    for x in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if not x.IsA(UsdGeom.Mesh) or not x.HasAPI(UsdPhysics.CollisionAPI) or not x.HasAPI(UsdPhysics.MeshCollisionAPI): continue
        if UsdPhysics.MeshCollisionAPI(x).GetApproximationAttr().Get() != "convexHull" or x.HasAPI(UsdPhysics.RigidBodyAPI) or x.GetChildren(): continue
        P = np.array(UsdGeom.Mesh(x).GetPointsAttr().Get(), float)
        try: e = ConvexHull(P, qhull_options="QJ").equations[:, :3] if len(P) > 3 else None
        except Exception: continue                               # flat: the simulator makes its own of it, as before
        if e is not None and np.ptp(P @ e.T, axis=0).min() < thin: exact_hull(UsdGeom.Mesh(x)); n += 1
    return n


def add_printed_tool(A, robot_root, groups, tid, printed_dir):
    """Copy the printer's USD geometry (visual mesh + convex hulls) onto the finger links (finger_pair) or the hand
    (flange_tool) as a new tool group `tid`. Returns a dict of tool parameters for the runtime."""
    import json as _json
    from pathlib import Path as _P
    printed_dir = _P(printed_dir)
    rep = _json.loads((printed_dir / "report.json").read_text())
    d = rep["design"]; props = rep["properties"]
    src = Usd.Stage.Open(str(printed_dir / "tool.usda"))
    st = A.stage
    color = (0.80, 0.79, 0.75) if d["material"] == "PA12" else (0.17, 0.18, 0.20)
    vmat = A.mat("Printed_" + d["material"], color, .75 if d["material"] == "PA12" else .9)
    pm = A.pmat("printed_" + d["material"], props["mu_static"], props["mu_dynamic"], "min")
    groups[tid] = {"roots": [], "colliders": []}
    if d["mount"] == "finger_pair":
        targets = [("Left", robot_root + "/panda_leftfinger", (0, 0, 0)), ("Right", robot_root + "/panda_rightfinger", (0, 0, 0))]
    else:
        targets = [("Tool", robot_root + "/panda_hand", (0, 0, FLANGE_TOOL_Z))]
    for side, link, off in targets:
        root = f"{link}/Tool_{tid}"
        A.xform(root, off)
        groups[tid]["roots"].append(root)
        meshes = [(UsdGeom.Mesh(p), str(p.GetPath())[len(f"/Tool/{side}"):]) for p in Usd.PrimRange(src.GetPrimAtPath(f"/Tool/{side}")) if p.IsA(UsdGeom.Mesh)]; drawn = {}
        if EXACT_HULLS:
            hulls = [(rel, np.array(g.GetPointsAttr().Get(), float)) for g, rel in meshes if "/Collision/" in rel]
            drawn = dict(zip([rel for rel, _ in hulls], inset([fewer_corners(P)[0] if len(P) > 30 else P for _, P in hulls])))          # up to 30 corners have at most 56 faces
        for g, rel in meshes:
            dst = UsdGeom.Mesh.Define(st, root + rel)
            dst.CreatePointsAttr(g.GetPointsAttr().Get()); dst.CreateFaceVertexCountsAttr(g.GetFaceVertexCountsAttr().Get())
            dst.CreateFaceVertexIndicesAttr(g.GetFaceVertexIndicesAttr().Get()); dst.CreateSubdivisionSchemeAttr("none")
            if "/Collision/" in rel:
                rest = 0.0
                if EXACT_HULLS:
                    V, rest = drawn[rel]; V, T = fewer_corners(V)
                    dst.GetPointsAttr().Set([Gf.Vec3f(*map(float, v)) for v in V]); dst.GetFaceVertexCountsAttr().Set([3] * len(T))
                    dst.GetFaceVertexIndicesAttr().Set([int(i) for t in T for i in t])
                    exact_hull(dst)
                A.make_collider(dst.GetPrim(), pm, .0008 + rest)
                if rest: PhysxSchema.PhysxCollisionAPI(dst.GetPrim()).GetRestOffsetAttr().Set(rest)
                UsdGeom.Imageable(dst).MakeInvisible()
                groups[tid]["colliders"].append(str(dst.GetPath()))
            else:
                UsdShade.MaterialBindingAPI.Apply(dst.GetPrim()).Bind(vmat)
    tcp = d.get("tcp_mm", [0, 0, props["bbox_mm"][1][2]])
    base_z = FINGER_BASE_Z if d["mount"] == "finger_pair" else FLANGE_TOOL_Z
    TOOLS_PUBLIC_TCP[tid] = base_z + tcp[2] / 1000.0
    TOOLS_TCP_XY[tid] = (tcp[0] / 1000.0, tcp[1] / 1000.0) if d["mount"] == "flange_tool" else (0.0, 0.0)
    out = {"tid": tid, "name": d.get("name"), "mount": d["mount"], "material": d["material"], "tcp_hand_z": TOOLS_PUBLIC_TCP[tid], "tcp_hand_xy": list(TOOLS_TCP_XY[tid]),
           "grip_force_N": props.get("grip_force_limit_N_per_jaw"), "render": str(printed_dir / "render.png"), "report": rep}
    vc = d.get("vacuum_cup")
    if vc:
        out["vacuum"] = {"lip_hand_z": FLANGE_TOOL_Z + vc["center_mm"][2] / 1000.0, "center_xy": [vc["center_mm"][0] / 1000.0, vc["center_mm"][1] / 1000.0],
                         "radius": vc["lip_diameter_mm"] / 2000.0, "holding_force_N": rep["checks"]["vacuum_cup"]["holding_force_N"]}
    out["bbox_mm"] = props["bbox_mm"]
    return out



SIMREADY = _paths.NVIDIA + "/Assets/simready_content/common_assets/props"   # NVIDIA SimReady props (mirrored in the image)


def add_ref_prop(A, path, url, xy, yaw_deg=0.0, floor_z=0.0, fit_height=None):
    """Visual-only referenced prop (e.g. NVIDIA SimReady). Reads the asset's metersPerUnit / upAxis, converts to the
    task stage (m, Z up), puts its bbox bottom on floor_z and its bbox centre at xy, rotated by yaw. Physics on the
    referenced prims is disabled (backdrop only). Returns the placed size (m)."""
    st = A.stage
    src = Usd.Stage.Open(url)
    mpu = UsdGeom.GetStageMetersPerUnit(src) or 0.01
    up = UsdGeom.GetStageUpAxis(src)
    outer = UsdGeom.Xform.Define(st, path)
    inner = UsdGeom.Xform.Define(st, path + "/Asset")
    inner.GetPrim().GetReferences().AddReference(url)
    xf = UsdGeom.Xformable(inner.GetPrim()); xf.ClearXformOpOrder()
    s = mpu
    if up == "Y":
        xf.AddRotateXOp().Set(90.0)
    xf.AddScaleOp().Set(Gf.Vec3f(s, s, s))
    bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeLocalBound(inner.GetPrim())
    rng = bb.ComputeAlignedRange()
    lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
    # bbox in the outer (unrotated) frame -> center/bottom
    k = 1.0
    if fit_height is not None and hi[2] - lo[2] > 1e-6:
        k = fit_height / (hi[2] - lo[2])
    c = (lo + hi) / 2 * k
    ox = UsdGeom.Xformable(outer.GetPrim()); ox.ClearXformOpOrder()
    ox.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]), float(xy[1]), float(floor_z)))
    ox.AddRotateZOp().Set(float(yaw_deg))
    ox.AddScaleOp().Set(Gf.Vec3f(k, k, k))
    ox.AddTranslateOp(opSuffix="center").Set(Gf.Vec3d(-c[0] / k, -c[1] / k, -lo[2]))
    for p in Usd.PrimRange(inner.GetPrim()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
    return {"url": url, "meters_per_unit": mpu, "up": up, "size_m": ((hi - lo) * k).round(3).tolist(), "xy": list(xy), "yaw": yaw_deg}


def textured(A, name, color_path, rough_path=None, normal_path=None, uv=(1, 1), tint=(1, 1, 1), rough=None, metal=None):
    from robodiy_sim import render_quality as rq
    if name in A.mats:
        return A.mats[name]
    kw = dict(albedo=color_path, color=tint, uv_scale=uv)
    if rough_path: kw["roughness"] = rough_path
    elif rough is not None: kw["roughness_value"] = rough
    if normal_path: kw["normal"] = normal_path
    m, _ = rq.create_textured_pbr(A.stage, ROOT + "/Looks/" + name, **kw)
    A.mats[name] = m
    return m


def cone_ring_colliders(A, path, center, r_in0, r_in1, r_out, z0, z1, pmat, n=36, visual_mat=None):
    """Static ring whose inner face is a cone (radius r_in0 at z0 -> r_in1 at z1), e.g. a 45-degree mouth chamfer of a
    bore. n convex segments; inner faces tangent to the cone."""
    cx, cy = center[0], center[1]; out = []; half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr, z in ((r_in0 / math.cos(half), z0), (r_in1 / math.cos(half), z1), (r_out, z0), (r_out, z1)):
                pts.append([cx + rr * c, cy + rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, visual_mat)
        A.make_collider(h, pmat, .0005)
        if visual_mat is None:
            UsdGeom.Imageable(h).MakeInvisible()
        out.append(h)
    return out
