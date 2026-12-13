"""Build the ABE visual parts in Blender and export them as glTF.

    blender --background --factory-startup --python blender/abe/build_abe.py

Writes, relative to the repository root:

    abe_description/meshes/abe_hull_visual.glb        everything that does not move
    abe_description/meshes/abe_propeller_visual.glb   one propeller, used three times
    abe_description/config/propellers.yaml            where the three propellers sit on the hull
    blender/abe/abe.blend                             the scene, for looking at in Blender

Every dimension is a named value in the PARAMETERS block. Geometry below it is written in the robot convention (x forward, y left, z up, meters) with the origin at the part's datum, and converted to Blender's convention (front toward -Y, up +Z) at the last step by B(). The glTF exporter then converts Blender to glTF with its +Y Up option, as the Honu glTF Asset Profile requires.
"""

import json
import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
MESH_DIR = os.path.join(REPO, "abe_description", "meshes")
CONFIG_DIR = os.path.join(REPO, "abe_description", "config")

# --------------------------------------------------------------------------
# PARAMETERS (meters, robot convention). The datum of the hull part, and so
# base_link, is where the lower hull's long axis meets the axis of the center
# post. Values marked [photo] are scaled from the reference photographs
# against the published figures; see commissions/commission-abe.yaml.
# --------------------------------------------------------------------------

# Lower hull: a cylinder with a rounded nose and a tail that sweeps up to the propeller.
LH_R = 0.23            # radius of the cylindrical section [photo]
LH_NOSE_X = 1.25       # nose tip
LH_NOSE_LEN = 0.30     # length of the rounded nose
LH_DOME_LEN = 0.045    # the tinted dome at the very tip
LH_TAPER_X = -0.35     # where the tail taper starts
LH_TAIL_X = -1.15      # end of the tail cone, where the propeller hub mates
LH_TAIL_R = 0.05
LH_TAIL_Z = 0.15       # the tail rises: the propeller axis sits above the hull axis

# Upper pods: two teardrops side by side.
POD_R = 0.267          # maximum radius: 21 in diameter (Woodford 1991)
POD_Y = 0.43           # lateral offset of each pod axis from the centerline [photo]
POD_Z = 1.00           # height of the pod axes above the lower hull axis [photo]
POD_NOSE_X = 1.00       # pod length 2.13 m, 7 ft (Woodford 1991)
POD_MAX_X = 0.35       # station of maximum radius
POD_TAIL_X = -1.13
POD_TAIL_R = 0.05

# Propellers and their ring guards.
PROP_R = 0.229         # propeller radius: 18 in diameter (Woodford 1991)
PROP_PITCH = 0.25      # geometric pitch
PROP_HUB_R = 0.028
PROP_HUB_LEN = 0.045
RING_R = 0.275         # ring guard radius
RING_W = 0.045         # ring width along the axis
RING_T = 0.005         # ring thickness
RING_STAY_LEN = 0.50   # how far forward of the ring the stays meet the body

# Structure between the lower hull and the pods.
STRUT_FWD_X = 0.45
STRUT_AFT_X = -0.30
STRUT_W = 0.11         # fore and aft width of a main strut
STRUT_T = 0.05         # thickness of a main strut
STRUT_FOOT_Y = 0.09    # where a main strut meets the lower hull
POST_R = 0.05          # the center post
BRACE_R = 0.028        # the diagonal braces
BRIDGE_X0, BRIDGE_X1 = -0.20, 0.50   # the plate between the pods
BRIDGE_T = 0.035
TUNNEL_X, TUNNEL_R = 0.25, 0.10      # vertical thruster tunnel through the plate

SKIN = 0.004           # how far a painted patch stands off the surface under it

SEG = 48               # segments around a body of revolution

SERIF_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSerif-Bold.ttf"
SANS_BOLD = "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"

# name: (base color RGB in sRGB 0..1, metallic, roughness)
MATERIALS = {
    "pod_paint":      ((0.72, 0.04, 0.04), 0.0, 0.30),
    "hull_paint":     ((0.93, 0.93, 0.90), 0.0, 0.35),
    "aluminum":       ((0.78, 0.78, 0.76), 0.95, 0.45),   # bare metal; below 1.0 so the exporter writes the factor instead of leaving the default
    "black_trim":     ((0.03, 0.03, 0.03), 0.0, 0.55),
    "keel_fairing":   ((0.74, 0.70, 0.36), 0.0, 0.60),
    "nose_dome":      ((0.60, 0.76, 0.82), 0.0, 0.10),
    "hub_gray":       ((0.45, 0.46, 0.47), 0.0, 0.50),
    "marking_white":  ((0.95, 0.95, 0.95), 0.0, 0.50),
    "marking_yellow": ((0.90, 0.72, 0.10), 0.0, 0.50),
    "propeller":      ((0.04, 0.04, 0.04), 0.0, 0.40),
}


def B(x, y, z):
    """Robot (x fwd, y left, z up) to Blender (front -Y, left +X, up +Z)."""
    return Vector((y, -x, z))


def srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def make_material(name):
    rgb, metallic, roughness = MATERIALS[name]
    mat = bpy.data.materials.get(name)
    if mat:
        return mat
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Base Color"].default_value = (*[srgb_to_linear(c) for c in rgb], 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


class Part:
    """One delivered part: a single mesh assembled in a bmesh, in robot coordinates."""

    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()
        self.mats = []

    def mat(self, name):
        if name not in self.mats:
            self.mats.append(name)
        return self.mats.index(name)

    def _faces(self, rows, material, closed_u=True, flip=False):
        """Skin a grid of vertex rows; rows[i][j], j wraps when closed_u."""
        mi = self.mat(material)
        out = []
        n = len(rows[0])
        for i in range(len(rows) - 1):
            for j in range(n if closed_u else n - 1):
                a, b = rows[i][j], rows[i][(j + 1) % n]
                c, d = rows[i + 1][(j + 1) % n], rows[i + 1][j]
                quad = [v for k, v in enumerate((a, b, c, d)) if v not in (a, b, c, d)[:k]]
                if len(quad) < 3:
                    continue
                if flip:
                    quad.reverse()
                try:
                    f = self.bm.faces.new(quad)
                except ValueError:
                    continue
                f.material_index = mi
                f.smooth = True
                out.append(f)
        return out

    def _outward(self, faces):
        """Make a closed shell face outward."""
        self.bm.normal_update()
        bmesh.ops.recalc_face_normals(self.bm, faces=faces)

    def cap(self, row, material, flip=False):
        row = list(row)
        if flip:
            row.reverse()
        f = self.bm.faces.new(row)
        f.material_index = self.mat(material)
        f.smooth = True
        return f

    def revolve(self, stations, material, cx=0.0, cy=0.0, seg=SEG, materials=None, cap_ends=True):
        """Body of revolution about the x axis.

        stations: list of (x, radius, z_center_offset). A radius of zero makes a pole. materials, if given, names the material of each band between consecutive stations.
        """
        rows = []
        for (x, r, dz) in stations:
            if r <= 1e-9:
                v = self.bm.verts.new((x + cx, cy, dz))
                rows.append([v] * seg)
            else:
                rows.append([
                    self.bm.verts.new((x + cx, cy + r * math.cos(2 * math.pi * j / seg), dz + r * math.sin(2 * math.pi * j / seg)))
                    for j in range(seg)
                ])
        faces = []
        for i in range(len(rows) - 1):
            m = materials[i] if materials else material
            faces += self._faces(rows[i:i + 2], m)
        if cap_ends:
            if stations[0][1] > 1e-9:
                faces.append(self.cap(rows[0], materials[0] if materials else material))
            if stations[-1][1] > 1e-9:
                faces.append(self.cap(rows[-1], materials[-1] if materials else material))
        self._outward(faces)
        return rows

    def tube(self, p0, p1, radius, material, seg=16):
        """Capped round tube from p0 to p1."""
        p0, p1 = Vector(p0), Vector(p1)
        axis = (p1 - p0).normalized()
        ref = Vector((0, 0, 1)) if abs(axis.z) < 0.9 else Vector((1, 0, 0))
        u = axis.cross(ref).normalized()
        w = axis.cross(u)
        rows = []
        for p in (p0, p1):
            rows.append([self.bm.verts.new(p + radius * (math.cos(2 * math.pi * j / seg) * u + math.sin(2 * math.pi * j / seg) * w)) for j in range(seg)])
        faces = self._faces(rows, material)
        faces += [self.cap(rows[0], material, flip=True), self.cap(rows[1], material)]
        self._outward(faces)

    def beam(self, p0, p1, width, thickness, material, width_dir=(1, 0, 0), bands=()):
        """Rectangular beam from p0 to p1. width is measured along width_dir.

        bands: (start_fraction, end_fraction, material) stretches painted a different material.
        """
        p0, p1 = Vector(p0), Vector(p1)
        axis = (p1 - p0).normalized()
        wd = Vector(width_dir)
        wd = (wd - wd.dot(axis) * axis).normalized()
        td = axis.cross(wd)
        cuts = sorted({0.0, 1.0, *[b[0] for b in bands], *[b[1] for b in bands]})
        rows = []
        for t in cuts:
            c = p0.lerp(p1, t)
            rows.append([self.bm.verts.new(c + sw * width / 2 * wd + st * thickness / 2 * td) for (sw, st) in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
        faces = []
        for i in range(len(cuts) - 1):
            mid = (cuts[i] + cuts[i + 1]) / 2
            m = next((b[2] for b in bands if b[0] <= mid <= b[1]), material)
            faces += self._faces(rows[i:i + 2], m)
        faces += [self.cap(rows[0], material, flip=True), self.cap(rows[-1], material)]
        for f in faces:
            f.smooth = False
        self._outward(faces)

    def box(self, lo, hi, material):
        self.beam(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]), ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2]), hi[0] - lo[0], hi[1] - lo[1], material)

    def ring(self, center, radius, width, thickness, material, seg=SEG):
        """Flat hoop about the x axis, centered at center."""
        cx, cy, cz = center
        prof = [(width / 2, radius + thickness), (-width / 2, radius + thickness), (-width / 2, radius), (width / 2, radius)]
        rows = []
        for (dx, r) in prof + prof[:1]:
            rows.append([self.bm.verts.new((cx + dx, cy + r * math.cos(2 * math.pi * j / seg), cz + r * math.sin(2 * math.pi * j / seg))) for j in range(seg)])
        self._outward(self._faces(rows, material))

    def patch(self, surface, u_range, v_range, material, nu=24, nv=12, outward=None):
        """A painted patch: surface(u, v) -> point, skinned over a grid and wound to face outward(point)."""
        rows = []
        for i in range(nu + 1):
            u = u_range[0] + (u_range[1] - u_range[0]) * i / nu
            rows.append([self.bm.verts.new(surface(u, v_range[0] + (v_range[1] - v_range[0]) * j / nv)) for j in range(nv + 1)])
        faces = self._faces(rows, material, closed_u=False)
        self.bm.normal_update()
        for f in faces:
            if f.normal.dot(outward(f.calc_center_median())) < 0:
                f.normal_flip()

    def text(self, string, font_path, height, place, material, outward, align="CENTER"):
        """Lettering wrapped onto a surface. place(s, t) maps text-plane coordinates (s along the line, t up the letters) to a point."""
        curve = bpy.data.curves.new("txt", "FONT")
        curve.body = string
        curve.size = height
        curve.align_x = align
        curve.align_y = "CENTER"
        if os.path.exists(font_path):
            curve.font = bpy.data.fonts.load(font_path)
        obj = bpy.data.objects.new("txt", curve)
        bpy.context.scene.collection.objects.link(obj)
        dg = bpy.context.evaluated_depsgraph_get()
        mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
        tb = bmesh.new()
        tb.from_mesh(mesh)
        bmesh.ops.triangulate(tb, faces=tb.faces[:])
        # Split long edges so the letters follow the curve of the surface.
        for _ in range(6):
            long_edges = [e for e in tb.edges if e.calc_length() > 0.03]
            if not long_edges:
                break
            bmesh.ops.subdivide_edges(tb, edges=long_edges, cuts=1)
            bmesh.ops.triangulate(tb, faces=[f for f in tb.faces if len(f.verts) > 3])
        mi = self.mat(material)
        vmap = {v: self.bm.verts.new(place(v.co.x, v.co.y)) for v in tb.verts}
        new_faces = []
        for f in tb.faces:
            try:
                nf = self.bm.faces.new([vmap[v] for v in f.verts])
            except ValueError:
                continue
            nf.material_index = mi
            nf.smooth = True
            new_faces.append(nf)
        self.bm.normal_update()
        for f in new_faces:
            if f.normal.dot(outward(f.calc_center_median())) < 0:
                f.normal_flip()
        tb.free()
        bpy.data.objects.remove(obj)
        bpy.data.meshes.remove(mesh)
        bpy.data.curves.remove(curve)

    def finish(self):
        """Turn the bmesh into the Blender object that gets exported."""
        bm = self.bm
        bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
        bmesh.ops.dissolve_degenerate(bm, edges=bm.edges[:], dist=1e-7)
        # Robot coordinates to Blender coordinates.
        for v in bm.verts:
            v.co = B(*v.co)
        bm.normal_update()
        # Hard edges where the part has them.
        for e in bm.edges:
            if len(e.link_faces) == 2:
                e.smooth = e.calc_face_angle(0.0) < math.radians(38)
                if not (e.link_faces[0].smooth and e.link_faces[1].smooth):
                    e.smooth = False
        for f in bm.faces:
            f.smooth = True
        bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 4])
        mesh = bpy.data.meshes.new(self.name + "_mesh")
        bm.to_mesh(mesh)
        bm.free()
        for m in self.mats:
            mesh.materials.append(make_material(m))
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        # A UV set is required by the profile even though nothing is textured.
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.uv.smart_project(angle_limit=math.radians(66), island_margin=0.002)
        bpy.ops.object.mode_set(mode="OBJECT")
        return obj


# --------------------------------------------------------------------------
# Shapes
# --------------------------------------------------------------------------

def lower_hull_radius(x):
    """Radius and center height of the lower hull at station x."""
    if x >= LH_NOSE_X - LH_NOSE_LEN:
        t = (x - (LH_NOSE_X - LH_NOSE_LEN)) / LH_NOSE_LEN
        return LH_R * math.sqrt(max(0.0, 1 - t ** 2.4)), 0.0
    if x >= LH_TAPER_X:
        return LH_R, 0.0
    t = (LH_TAPER_X - x) / (LH_TAPER_X - LH_TAIL_X)
    s = t * t * (3 - 2 * t)
    return LH_R + (LH_TAIL_R - LH_R) * (0.35 * t + 0.65 * s), LH_TAIL_Z * s


def pod_radius(x):
    """Radius of a pod at station x."""
    if x >= POD_MAX_X:
        t = (x - POD_MAX_X) / (POD_NOSE_X - POD_MAX_X)
        return POD_R * math.sqrt(max(0.0, 1 - t ** 2.2))
    t = (POD_MAX_X - x) / (POD_MAX_X - POD_TAIL_X)
    return POD_TAIL_R + (POD_R - POD_TAIL_R) * (1 - t ** 1.7)


def nose_stations(nose_x, length, n, fn):
    """Fine stations over a rounded nose, starting at the pole."""
    out = []
    for i in range(n + 1):
        x = nose_x - length * (1 - math.cos(i / n * math.pi / 2))
        r = fn(x)
        out.append((x, *r) if isinstance(r, tuple) else (x, r, 0.0))
    return out


def build_hull():
    p = Part("abe_hull")

    # ---- lower hull ----
    st = nose_stations(LH_NOSE_X, LH_NOSE_LEN, 14, lower_hull_radius)
    st += [(x, *lower_hull_radius(x)) for x in (0.4, 0.0, -0.3, LH_TAPER_X)]
    n_tail = 14
    st += [(LH_TAPER_X + (LH_TAIL_X - LH_TAPER_X) * i / n_tail, *lower_hull_radius(LH_TAPER_X + (LH_TAIL_X - LH_TAPER_X) * i / n_tail)) for i in range(1, n_tail + 1)]
    mats = []
    for i in range(len(st) - 1):
        xm = (st[i][0] + st[i + 1][0]) / 2
        if xm > LH_NOSE_X - LH_DOME_LEN:
            mats.append("nose_dome")
        elif xm < LH_TAIL_X + 0.13:
            mats.append("hub_gray")
        else:
            mats.append("hull_paint")
    p.revolve(st, "hull_paint", materials=mats)

    def lh_surface(off):
        def s(x, ang):
            r, dz = lower_hull_radius(x)
            return Vector((x, (r + off) * math.cos(ang), dz + (r + off) * math.sin(ang)))
        return s

    def lh_out(c):
        return Vector((0, c.y, c.z - lower_hull_radius(c.x)[1]))

    # Keel fairing: the tan strip along the bottom.
    p.patch(lh_surface(SKIN), (1.02, -0.62), (math.radians(-128), math.radians(-52)), "keel_fairing", nu=30, nv=10, outward=lh_out)
    # Open bay amidships, seen as a dark recess on each side.
    for sgn in (1, -1):
        a0, a1 = (math.radians(-62), math.radians(-8)) if sgn > 0 else (math.radians(188), math.radians(242))
        p.patch(lh_surface(SKIN * 1.5), (0.20, -0.22), (a0, a1), "black_trim", nu=8, nv=8, outward=lh_out)

    # Lettering on both sides of the lower hull.
    def lh_text_place(sgn, x0, ang0):
        def place(s, t):
            # s runs toward the stern on the port side and toward the bow... the text must read left to right from outside.
            x = x0 - sgn * s
            ang = ang0 + t / LH_R
            r, dz = lower_hull_radius(x)
            return Vector((x, sgn * (r + SKIN) * math.cos(ang), dz + (r + SKIN) * math.sin(ang)))
        return place

    for sgn in (1, -1):   # +1 port, -1 starboard
        p.text("ABE", SERIF_BOLD, 0.17, lh_text_place(sgn, 0.78, math.radians(14)), "black_trim", lh_out)
        p.text("WHOI • NSF", SERIF_BOLD, 0.075, lh_text_place(sgn, 0.76, math.radians(-22)), "black_trim", lh_out)

    # ---- upper pods ----
    for sgn in (1, -1):
        cy = sgn * POD_Y
        st = nose_stations(POD_NOSE_X, POD_NOSE_X - POD_MAX_X, 16, pod_radius)
        n_aft = 20
        st += [(POD_MAX_X + (POD_TAIL_X - POD_MAX_X) * i / n_aft, pod_radius(POD_MAX_X + (POD_TAIL_X - POD_MAX_X) * i / n_aft), 0.0) for i in range(1, n_aft + 1)]
        st = [(x, r, POD_Z) for (x, r, _) in st]
        mats = ["hub_gray" if (st[i][0] + st[i + 1][0]) / 2 < POD_TAIL_X + 0.13 else "pod_paint" for i in range(len(st) - 1)]
        p.revolve(st, "pod_paint", cy=cy, materials=mats)

        def pod_out(c, cy=cy):
            return Vector((0, c.y - cy, c.z - POD_Z))

        def pod_place(x0, ang0, cy=cy, sgn=sgn):
            def place(s, t):
                x = x0 - sgn * s
                ang = ang0 + t / POD_R
                r = pod_radius(x) + SKIN
                return Vector((x, cy + sgn * r * math.cos(ang), POD_Z + r * math.sin(ang)))
            return place

        # "NCC 1701/B" on the outboard side, near the nose.
        p.text("NCC 1701/B", SANS_BOLD, 0.075, pod_place(0.52, math.radians(-16)), "marking_white", pod_out)

        # The yellow roundel above it.
        def roundel(u, v, cy=cy, sgn=sgn):
            x = 0.60 + u * math.cos(v)
            ang = math.radians(12) + u * math.sin(v) / POD_R
            r = pod_radius(x) + SKIN
            return Vector((x, cy + sgn * r * math.cos(ang), POD_Z + r * math.sin(ang)))
        p.patch(roundel, (0.0, 0.06), (0.0, 2 * math.pi), "marking_yellow", nu=3, nv=24, outward=pod_out)

        # Strobe and antenna stub on top.
        p.tube((0.45, cy, POD_Z + pod_radius(0.45) - 0.01), (0.45, cy, POD_Z + pod_radius(0.45) + 0.07), 0.018, "hub_gray", seg=12)
        p.tube((0.45, cy, POD_Z + pod_radius(0.45) + 0.07), (0.45, cy, POD_Z + pod_radius(0.45) + 0.11), 0.022, "marking_white", seg=12)

    # ---- bridge plate between the pods, with the vertical thruster tunnel ----
    half = POD_Y - 0.12
    p.box((BRIDGE_X0, -half, POD_Z - 0.03 - BRIDGE_T), (BRIDGE_X1, half, POD_Z - 0.03), "hull_paint")
    for zz, up in ((POD_Z - 0.03 + SKIN, 1), (POD_Z - 0.03 - BRIDGE_T - SKIN, -1)):
        def disk(u, v, zz=zz):
            return Vector((TUNNEL_X + u * math.cos(v), u * math.sin(v), zz))
        p.patch(disk, (0.0, TUNNEL_R), (0.0, 2 * math.pi), "black_trim", nu=2, nv=28, outward=lambda c, up=up: Vector((0, 0, up)))

    # ---- struts ----
    for sgn in (1, -1):
        for x in (STRUT_FWD_X, STRUT_AFT_X):
            foot = (x, sgn * STRUT_FOOT_Y, math.sqrt(LH_R ** 2 - STRUT_FOOT_Y ** 2) - 0.02)
            head_y = sgn * (POD_Y - 0.10)
            head = (x, head_y, POD_Z - math.sqrt(max(0.0, pod_radius(x) ** 2 - 0.10 ** 2)) + 0.02)
            p.beam(foot, head, STRUT_W, STRUT_T, "aluminum", width_dir=(1, 0, 0), bands=((0.42, 0.62, "black_trim"),))
        # Diagonal brace: from the lower hull forward, up and aft to the pod.
        p.tube((0.30, sgn * 0.09, LH_R - 0.03), (-0.62, sgn * (POD_Y - 0.08), POD_Z - pod_radius(-0.62) + 0.03), BRACE_R, "aluminum")
    # Center post up to the bridge plate.
    p.tube((0.0, 0.0, LH_R - 0.02), (0.0, 0.0, POD_Z - 0.03 - BRIDGE_T + 0.005), POST_R, "aluminum", seg=20)

    # ---- ring guards ----
    props = {}

    def guard(name, cx, cy, cz, body):
        part_center = (cx - PROP_HUB_LEN / 2, cy, cz)
        p.ring(part_center, RING_R, RING_W, RING_T, "aluminum")
        xr = cx + RING_STAY_LEN
        rb, bz = body(xr)
        for k in range(4):
            a = math.pi / 4 + math.pi / 2 * k
            ca, sa = math.cos(a), math.sin(a)
            p_ring = (part_center[0], cy + (RING_R + RING_T / 2) * ca, cz + (RING_R + RING_T / 2) * sa)
            p_body = (xr, cy + (rb - 0.012) * ca, bz + (rb - 0.012) * sa)
            p.beam(p_body, p_ring, 0.032, 0.005, "aluminum", width_dir=(0, -sa, ca))
        props[name] = {"xyz": [round(cx, 4), round(cy, 4), round(cz, 4)]}

    guard("lower", LH_TAIL_X, 0.0, LH_TAIL_Z, lower_hull_radius)
    guard("port", POD_TAIL_X, POD_Y, POD_Z, lambda x: (pod_radius(x), POD_Z))
    guard("starboard", POD_TAIL_X, -POD_Y, POD_Z, lambda x: (pod_radius(x), POD_Z))

    return p.finish(), props


def build_propeller():
    """Two-bladed propeller. Datum: on the spin axis, in the forward face of the hub. Thrust is toward +x; the hub and spinner extend aft."""
    p = Part("abe_propeller")
    L = PROP_HUB_LEN
    p.revolve([(0.0, PROP_HUB_R, 0.0), (-L, PROP_HUB_R, 0.0), (-L - 0.02, PROP_HUB_R * 0.8, 0.0), (-L - 0.04, PROP_HUB_R * 0.45, 0.0), (-L - 0.05, 0.0, 0.0)], "propeller", seg=20)

    n_r, n_c = 14, 8
    for blade in (0, 1):
        rot = Matrix.Rotation(math.pi * blade, 3, "X")
        rows = []
        for i in range(n_r + 1):
            s = i / n_r
            r = PROP_HUB_R * 0.7 + (PROP_R - PROP_HUB_R * 0.7) * s
            # Chord: narrow at the root, widest near 45 percent radius, rounded at the tip.
            chord = 0.018 + 0.034 * math.sin(math.pi * min(1.0, s * 1.02) ** 0.75) ** 0.8
            if s > 0.9:
                chord *= math.sqrt(max(0.02, 1 - ((s - 0.9) / 0.1) ** 2))
            thick = max(0.0025, 0.009 * (1 - s) + 0.0025)
            beta = math.atan2(PROP_PITCH, 2 * math.pi * max(r, 0.05))
            row = []
            for j in range(2 * n_c):
                a = 2 * math.pi * j / (2 * n_c)
                u = 0.5 * chord * math.cos(a)          # along the chord
                w = 0.5 * thick * math.sin(a)          # through the thickness
                # Blade along +z; tangential direction is +y. Right-handed: positive rotation about +x pushes water aft.
                y = u * math.cos(beta) - w * math.sin(beta)
                x = -L / 2 + u * math.sin(beta) + w * math.cos(beta)
                row.append(p.bm.verts.new(rot @ Vector((x, y, r))))
            rows.append(row)
        p._faces(rows, "propeller")
        p.cap(rows[0], "propeller", flip=True)
        p.cap(rows[-1], "propeller")
    p.bm.normal_update()
    bmesh.ops.recalc_face_normals(p.bm, faces=p.bm.faces[:])
    return p.finish()


def export(obj, path):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.gltf(
        filepath=path,
        export_format="GLB",
        export_yup=True,
        use_selection=True,
        export_apply=True,
        export_texcoords=True,
        export_normals=True,
        export_materials="EXPORT",
        export_cameras=False,
        export_lights=False,
        export_animations=False,
        export_draco_mesh_compression_enable=False,
        export_copyright="Copyright 2026 Honu Robotics",
        will_save_settings=True,
    )


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    hull, props = build_hull()
    prop = build_propeller()

    os.makedirs(MESH_DIR, exist_ok=True)
    os.makedirs(CONFIG_DIR, exist_ok=True)
    export(hull, os.path.join(MESH_DIR, "abe_hull_visual.glb"))
    export(prop, os.path.join(MESH_DIR, "abe_propeller_visual.glb"))

    with open(os.path.join(CONFIG_DIR, "propellers.yaml"), "w") as f:
        f.write("# Generated by blender/abe/build_abe.py. Do not edit. Propeller datum positions in base_link, meters.\n")
        json.dump(props, f, indent=2)
        f.write("\n")

    for name, d in props.items():
        print("PROP", name, d)
    for o in (hull, prop):
        dims = o.dimensions
        print("PART", o.name, "tris", sum(len(pl.vertices) - 2 for pl in o.data.polygons), "size(blender xyz)", [round(v, 3) for v in dims])
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "abe.blend"))


if __name__ == "__main__":
    main()
