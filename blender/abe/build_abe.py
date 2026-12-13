# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build the ABE visual parts in Blender and export them as glTF.

    blender --background --factory-startup --python blender/abe/build_abe.py

Writes, relative to the repository root:

    abe_description/meshes/abe_hull_visual.glb        everything that does not move
    abe_description/meshes/abe_propeller_cw_visual.glb    clockwise propeller
    abe_description/meshes/abe_propeller_ccw_visual.glb   its mirror image
    abe_description/config/propellers.yaml            where the three propellers sit on the hull
    abe_gazebo/models/abe/model.sdf                   the static Gazebo model, same placement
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
SDF_DIR = os.path.join(REPO, "abe_gazebo", "models", "abe")

# --------------------------------------------------------------------------
# PARAMETERS (meters, robot convention). The datum of the hull part, and so
# base_link, is where the lower hull's long axis meets the axis of the center
# post. Values marked [photo] are scaled from the reference photographs
# against the published figures; see commissions/commission-abe.yaml.
# --------------------------------------------------------------------------

# Lower hull: slab-sided, deeper than it is wide, with a rounded nose and a tail that sweeps up to the propeller.
LH_W = 0.19            # half width [photo]
LH_H = 0.27            # half height [photo]
LH_R = LH_W
LH_NOSE_X = 1.25       # nose tip
LH_NOSE_LEN = 0.30     # length of the rounded nose
LH_DOME_LEN = 0.018    # the tinted dome at the very tip
LH_TAPER_X = -0.35     # where the tail taper starts
LH_TAIL_X = -1.15      # end of the tail cone, where the propeller hub mates
LH_TAIL_R = 0.05
LH_TAIL_Z = 0.20       # the tail rises: the propeller axis sits above the hull axis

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
BRIDGE_X0, BRIDGE_X1 = -0.48, 0.50   # the plate between the pods
BRIDGE_T = 0.035
TUNNEL_XS, TUNNEL_R = (0.26, -0.24), 0.11   # the two vertical thruster tunnels through the plate
BAY_X0, BAY_X1 = 0.24, -0.20         # the open bay amidships in the lower hull
BAY_J = 7              # how many segments down from the widest point the bay opening reaches

SEAM_W = 0.005         # width of a seam between skin panels
SEAM_OFF = 0.002       # seams stand off the skin by this much, under the lettering
LH_SEAMS = (0.95, 0.42, -0.42)       # stations of the joints around the lower hull
STICKER_R = 0.075      # radius of the WHOI sticker on each pod

SKIN = 0.004           # how far a painted patch stands off the surface under it

SEG = 48               # segments around a body of revolution

SERIF_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSerif-Bold.ttf"
SANS_BOLD = "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"

# name: (base color RGB in sRGB 0..1, metallic, roughness)
MATERIALS = {
    "pod_paint":      ((0.72, 0.04, 0.04), 0.0, 0.14),
    "hull_paint":     ((0.93, 0.93, 0.90), 0.0, 0.35),
    "aluminum":       ((0.78, 0.78, 0.76), 0.25, 0.45),   # bare metal, but mostly non-metallic on purpose: Gazebo has no environment reflections, so a fully metallic surface renders black there
    "black_trim":     ((0.03, 0.03, 0.03), 0.0, 0.55),
    "keel_fairing":   ((0.74, 0.70, 0.36), 0.0, 0.60),
    "nose_dome":      ((0.60, 0.76, 0.82), 0.0, 0.10),
    "hub_gray":       ((0.45, 0.46, 0.47), 0.0, 0.50),
    "marking_white":  ((0.95, 0.95, 0.95), 0.0, 0.50),
    "whoi_sticker":   ((0.91, 0.73, 0.12), 0.0, 0.45),
    "propeller":      ((0.04, 0.04, 0.04), 0.0, 0.40),
    "housing":        ((0.66, 0.70, 0.22), 0.0, 0.45),
    "bay_liner":      ((0.10, 0.11, 0.12), 0.0, 0.80),
    "seam":           ((0.74, 0.74, 0.72), 0.0, 0.60),
}

# Materials whose base color comes from an image, relative to this script. The color in MATERIALS is then only what Blender's Solid view shows.
TEXTURES = {
    "whoi_sticker": "textures/whoi_sticker.png",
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
    if name in TEXTURES:
        img = bpy.data.images.load(os.path.join(HERE, TEXTURES[name]))
        img.name = "Albedo-" + name
        img.pack()
        tex = mat.node_tree.nodes.new("ShaderNodeTexImage")
        tex.image = img
        tex.extension = "EXTEND"
        mat.node_tree.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    else:
        bsdf.inputs["Base Color"].default_value = (*[srgb_to_linear(c) for c in rgb], 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    # The same values for Blender's Solid viewport shading, which does not read the node tree.
    mat.diffuse_color = (*[srgb_to_linear(c) for c in rgb], 1.0)
    mat.metallic = metallic
    mat.roughness = roughness
    return mat


class Part:
    """One delivered part: a single mesh assembled in a bmesh, in robot coordinates."""

    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()
        self.mats = []
        # Texture coordinates for the few textured patches, carried on the vertices until the UV map exists.
        self.su = self.bm.verts.layers.float.new("su")
        self.sv = self.bm.verts.layers.float.new("sv")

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

    def ring(self, center, radius, width, thickness, material, seg=SEG, axis=(1, 0, 0)):
        """Flat hoop about axis, centered at center."""
        c = Vector(center)
        ax = Vector(axis).normalized()
        ref = Vector((0, 0, 1)) if abs(ax.z) < 0.9 else Vector((1, 0, 0))
        u = ax.cross(ref).normalized()
        w = ax.cross(u)
        prof = [(width / 2, radius + thickness), (-width / 2, radius + thickness), (-width / 2, radius), (width / 2, radius)]
        rows = []
        for (d, r) in prof + prof[:1]:
            rows.append([self.bm.verts.new(c + d * ax + r * (math.cos(2 * math.pi * k / seg) * u + math.sin(2 * math.pi * k / seg) * w)) for k in range(seg)])
        self._outward(self._faces(rows, material))

    def face(self, pts, material, facing):
        """One flat polygon through pts, wound to face the direction given."""
        f = self.bm.faces.new([self.bm.verts.new(q) for q in pts])
        f.material_index = self.mat(material)
        f.smooth = False
        f.normal_update()
        if f.normal.dot(Vector(facing)) < 0:
            f.normal_flip()
        return f

    def plate_with_hole(self, center, hole_r, lo, hi, z_top, thickness, material, hole_material, n=32):
        """Rectangular plate lo..hi (x, y) with a round tunnel through it at center."""
        cx, cy = center
        angles = sorted({2 * math.pi * k / n for k in range(n)} | {math.atan2(y - cy, x - cx) % (2 * math.pi) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])})

        def rect(a):
            ca, sa = math.cos(a), math.sin(a)
            t = min(((hi[0] - cx) / ca if ca > 1e-9 else (lo[0] - cx) / ca if ca < -1e-9 else 1e9), ((hi[1] - cy) / sa if sa > 1e-9 else (lo[1] - cy) / sa if sa < -1e-9 else 1e9))
            return cx + t * ca, cy + t * sa

        m = len(angles)
        for k in range(m):
            a0, a1 = angles[k], angles[(k + 1) % m]
            c0 = (cx + hole_r * math.cos(a0), cy + hole_r * math.sin(a0))
            c1 = (cx + hole_r * math.cos(a1), cy + hole_r * math.sin(a1))
            r0, r1 = rect(a0), rect(a1)
            zt, zb = z_top, z_top - thickness
            self.face([(*c0, zt), (*r0, zt), (*r1, zt), (*c1, zt)], material, (0, 0, 1))
            self.face([(*c0, zb), (*r0, zb), (*r1, zb), (*c1, zb)], material, (0, 0, -1))
            am = (a0 + a1) / 2 if a1 > a0 else a0
            self.face([(*r0, zt), (*r1, zt), (*r1, zb), (*r0, zb)], material, ((r0[0] + r1[0]) / 2 - cx, (r0[1] + r1[1]) / 2 - cy, 0))
            self.face([(*c0, zt), (*c1, zt), (*c1, zb), (*c0, zb)], hole_material, (-(c0[0] + c1[0]) / 2 + cx, -(c0[1] + c1[1]) / 2 + cy, 0))

    def patch(self, surface, u_range, v_range, material, nu=24, nv=12, outward=None, uv=None):
        """A painted patch: surface(u, v) -> point, skinned over a grid and wound to face outward(point). uv(u, v), if given, is its texture coordinate."""
        rows = []
        for i in range(nu + 1):
            u = u_range[0] + (u_range[1] - u_range[0]) * i / nu
            row = []
            for j in range(nv + 1):
                v = v_range[0] + (v_range[1] - v_range[0]) * j / nv
                vert = self.bm.verts.new(surface(u, v))
                if uv:
                    vert[self.su], vert[self.sv] = uv(u, v)
                row.append(vert)
            rows.append(row)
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
        # Textured patches get the coordinates they were built with in place of the projected ones.
        textured = {i for i, m in enumerate(self.mats) if m in TEXTURES}
        if textured:
            bm = bmesh.new()
            bm.from_mesh(mesh)
            uvl = bm.loops.layers.uv.active
            su, sv = bm.verts.layers.float["su"], bm.verts.layers.float["sv"]
            for f in bm.faces:
                if f.material_index in textured:
                    for loop in f.loops:
                        loop[uvl].uv = (loop.vert[su], loop.vert[sv])
            bm.to_mesh(mesh)
            bm.free()
        for name in ("su", "sv"):
            if name in mesh.attributes:
                mesh.attributes.remove(mesh.attributes[name])
        return obj


# --------------------------------------------------------------------------
# Shapes
# --------------------------------------------------------------------------

def lower_hull_section(x):
    """Lower hull at station x: (corner radius, half height of the flat side, center height).

    The section is a stadium: two half circles joined by flat sides. It shrinks to a point at the nose and to a round stub at the tail.
    """
    if x >= LH_NOSE_X - LH_NOSE_LEN:
        t = (x - (LH_NOSE_X - LH_NOSE_LEN)) / LH_NOSE_LEN
        f = math.sqrt(max(0.0, 1 - t ** 2.4))
        return LH_W * f, (LH_H - LH_W) * f, 0.0
    if x >= LH_TAPER_X:
        return LH_W, LH_H - LH_W, 0.0
    t = (LH_TAPER_X - x) / (LH_TAPER_X - LH_TAIL_X)
    s = t * t * (3 - 2 * t)
    return LH_W + (LH_TAIL_R - LH_W) * (0.35 * t + 0.65 * s), (LH_H - LH_W) * (1 - s), LH_TAIL_Z * s


def lh_point(x, ang, off=0.0):
    """Point on the lower hull skin at station x and angle ang (0 at the port side, pi/2 at the top), stood off by off."""
    a, flat, dz = lower_hull_section(x)
    sn = math.sin(ang)
    sg = 1 if sn > 1e-9 else -1 if sn < -1e-9 else 0
    return Vector((x, (a + off) * math.cos(ang), dz + sg * flat + (a + off) * sn))


def lh_half_width(x, z):
    a, flat, dz = lower_hull_section(x)
    zz = abs(z - dz)
    return a if zz <= flat else a * math.sqrt(max(0.0, 1 - ((zz - flat) / a) ** 2))


def lh_top(y):
    """Height of the top of the lower hull's parallel section at lateral position y."""
    return LH_H - LH_W + math.sqrt(LH_W ** 2 - y ** 2)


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
        out.append((x, fn(x), 0.0))
    return out


def fixed_thruster(p, center, axis):
    """A small thruster that does not turn in this model: a motor and two blades."""
    c = Vector(center)
    ax = Vector(axis).normalized()
    ref = Vector((1, 0, 0)) if abs(ax.x) < 0.9 else Vector((0, 0, 1))
    u = ax.cross(ref).normalized()
    p.tube(c - 0.10 * ax, c + 0.08 * ax, 0.038, "hub_gray", seg=14)
    wd = (math.cos(math.radians(55)) * ax + math.sin(math.radians(55)) * ax.cross(u)).normalized()
    for sg in (1, -1):
        p.beam(c + 0.095 * ax + sg * 0.01 * u, c + 0.095 * ax + sg * (TUNNEL_R - 0.015) * u, 0.04, 0.005, "propeller", width_dir=sg * wd)
    p.tube(c + 0.08 * ax, c + 0.115 * ax, 0.02, "propeller", seg=12)


def build_hull():
    p = Part("abe_hull")

    # ---- lower hull ----
    xs = [LH_NOSE_X - LH_NOSE_LEN * (1 - math.cos(i / 14 * math.pi / 2)) for i in range(15)]
    xs += [0.6, BAY_X0, BAY_X1, LH_TAPER_X]
    xs += [LH_TAPER_X + (LH_TAIL_X - LH_TAPER_X) * i / 14 for i in range(1, 15)]
    rows = []
    for x in xs:
        if lower_hull_section(x)[0] < 1e-9:
            rows.append([p.bm.verts.new(lh_point(x, 0.0))] * SEG)
        else:
            rows.append([p.bm.verts.new(lh_point(x, 2 * math.pi * j / SEG)) for j in range(SEG)])
    # The bay is open on both sides, from the widest point of the section down to the keel fairing.
    half = SEG // 2
    bay_open = set(range(SEG - BAY_J, SEG)) | set(range(half, half + BAY_J))
    faces = []
    for i in range(len(xs) - 1):
        xm = (xs[i] + xs[i + 1]) / 2
        mat = "nose_dome" if xm > LH_NOSE_X - LH_DOME_LEN else "hub_gray" if xm < LH_TAIL_X + 0.13 else "hull_paint"
        mi = p.mat(mat)
        in_bay = BAY_X1 < xm < BAY_X0
        for j in range(SEG):
            if in_bay and j in bay_open:
                continue
            q = (rows[i][j], rows[i][(j + 1) % SEG], rows[i + 1][(j + 1) % SEG], rows[i + 1][j])
            q = [v for k, v in enumerate(q) if v not in q[:k]]
            if len(q) < 3:
                continue
            f = p.bm.faces.new(q)
            f.material_index = mi
            f.smooth = True
            faces.append(f)
    faces.append(p.cap(rows[-1], "hub_gray"))
    p._outward(faces)

    # Inside the bay: a bulkhead at each end, a deck above, a floor below and two housings running fore and aft.
    a_low = 2 * math.pi * (SEG - BAY_J) / SEG
    z_low = lh_point(0.0, a_low).z
    y_low = lh_point(0.0, a_low).y
    for xb, facing in ((BAY_X0, (-1, 0, 0)), (BAY_X1, (1, 0, 0))):
        p.face([lh_point(xb, 2 * math.pi * j / SEG, -0.001) for j in range(SEG)], "bay_liner", facing)
    p.face([(BAY_X0, LH_W, 0.0), (BAY_X0, -LH_W, 0.0), (BAY_X1, -LH_W, 0.0), (BAY_X1, LH_W, 0.0)], "bay_liner", (0, 0, -1))
    p.face([(BAY_X0, y_low, z_low), (BAY_X0, -y_low, z_low), (BAY_X1, -y_low, z_low), (BAY_X1, y_low, z_low)], "bay_liner", (0, 0, 1))
    for sgn in (1, -1):
        p.tube((BAY_X0, sgn * 0.092, -0.115), (BAY_X1, sgn * 0.092, -0.115), 0.082, "housing", seg=24)
        # White frames across the opening.
        for xf in (BAY_X0 - 0.10, BAY_X1 + 0.10):
            p.beam((xf, sgn * (y_low - 0.004), z_low + 0.004), (xf, sgn * (LH_W - 0.012), 0.0), 0.035, 0.02, "hull_paint")

    def lh_out(c):
        return Vector((0, c.y, c.z - lower_hull_section(c.x)[2]))

    # Keel fairing: the tan strip along the bottom.
    p.patch(lambda u, v: lh_point(u, v, SKIN), (1.02, -0.62), (math.radians(-128), math.radians(-52)), "keel_fairing", nu=30, nv=10, outward=lh_out)

    # Seams where the bolted skin panels meet: joints around the hull.
    for xs_ in LH_SEAMS:
        p.patch(lambda u, v: lh_point(u, v, SEAM_OFF), (xs_ + SEAM_W / 2, xs_ - SEAM_W / 2), (0.0, 2 * math.pi), "seam", nu=1, nv=SEG, outward=lh_out)

    # Lettering on the flat sides of the lower hull.
    def lh_text_place(sgn, x0, z0):
        def place(s, t):
            x = x0 - sgn * s    # read left to right from outside on either side
            z = z0 + t
            return Vector((x, sgn * (lh_half_width(x, z) + SKIN), z))
        return place

    for sgn in (1, -1):   # +1 port, -1 starboard
        p.text("ABE", SERIF_BOLD, 0.17, lh_text_place(sgn, 0.66, 0.085), "black_trim", lh_out)
        p.text("WHOI • NSF", SERIF_BOLD, 0.07, lh_text_place(sgn, 0.66, -0.07), "black_trim", lh_out)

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

        # The WHOI sticker above it: the emblem on a yellow disc.
        def sticker(u, v, cy=cy, sgn=sgn):
            x = 0.60 + u * math.cos(v)
            ang = math.radians(13) + u * math.sin(v) / POD_R
            r = pod_radius(x) + SKIN
            return Vector((x, cy + sgn * r * math.cos(ang), POD_Z + r * math.sin(ang)))

        def sticker_uv(u, v, sgn=sgn):
            # The image reads left to right from outside: toward the stern on the port side, toward the bow on the starboard side.
            return 0.5 - sgn * 0.5 * u / STICKER_R * math.cos(v), 0.5 + 0.5 * u / STICKER_R * math.sin(v)
        p.patch(sticker, (0.0, STICKER_R), (0.0, 2 * math.pi), "whoi_sticker", nu=6, nv=32, outward=pod_out, uv=sticker_uv)

        # Strobe on top.
        top = POD_Z + pod_radius(0.45)
        p.tube((0.45, cy, top - 0.01), (0.45, cy, top + 0.07), 0.018, "hub_gray", seg=12)
        p.tube((0.45, cy, top + 0.07), (0.45, cy, top + 0.11), 0.022, "marking_white", seg=12)
    # Whip antenna on the starboard pod.
    p.tube((0.66, -POD_Y, POD_Z + pod_radius(0.66) - 0.01), (0.66, -POD_Y, POD_Z + pod_radius(0.66) + 0.42), 0.006, "black_trim", seg=8)

    # ---- bridge plate between the pods, with the two vertical thrusters in their tunnels ----
    half_w = POD_Y - 0.12
    plate_top = POD_Z - 0.03
    spans = ((0.0, BRIDGE_X1), (BRIDGE_X0, 0.0))
    for (x0, x1), tx in zip(spans, TUNNEL_XS):
        p.plate_with_hole((tx, 0.0), TUNNEL_R, (x0, -half_w), (x1, half_w), plate_top, BRIDGE_T, "hull_paint", "black_trim")
        fixed_thruster(p, (tx, 0.0, plate_top - BRIDGE_T - 0.06), (0, 0, 1))
        p.tube((tx, -TUNNEL_R - 0.01, plate_top - BRIDGE_T - 0.01), (tx, TUNNEL_R + 0.01, plate_top - BRIDGE_T - 0.01), 0.009, "aluminum", seg=8)

    # ---- struts ----
    for sgn in (1, -1):
        for x in (STRUT_FWD_X, STRUT_AFT_X):
            foot = Vector((x, sgn * STRUT_FOOT_Y, lh_top(STRUT_FOOT_Y) - 0.02))
            head = Vector((x, sgn * (POD_Y - 0.10), POD_Z - math.sqrt(max(0.0, pod_radius(x) ** 2 - 0.10 ** 2)) + 0.02))
            p.beam(foot, head, STRUT_W, STRUT_T, "aluminum", width_dir=(1, 0, 0), bands=((0.52, 0.72, "black_trim"),))
        # Diagonal brace: from the lower hull forward, up and aft to the pod.
        p.tube((0.30, sgn * 0.09, lh_top(0.09) - 0.03), (-0.62, sgn * (POD_Y - 0.08), POD_Z - pod_radius(-0.62) + 0.03), BRACE_R, "aluminum")
    # Center post up to the bridge plate.
    p.tube((0.0, 0.0, LH_H - 0.02), (0.0, 0.0, plate_top - BRIDGE_T + 0.005), POST_R, "aluminum", seg=20)

    # ---- lifting bail: an arch over the bridge plate ----
    bail_top = POD_Z + POD_R + 0.16
    for sgn in (1, -1):
        p.tube((0.0, sgn * 0.15, plate_top - 0.005), (0.0, sgn * 0.07, bail_top), 0.02, "aluminum", seg=12)
    p.tube((0.0, -0.085, bail_top), (0.0, 0.085, bail_top), 0.02, "aluminum", seg=12)
    p.ring((0.0, 0.0, bail_top + 0.05), 0.035, 0.016, 0.014, "aluminum", seg=20)

    # ---- ring guards around the three main propellers ----
    props = {}

    def guard(name, part_name, axis, cx, cy, cz, body_point):
        ring_center = (cx - PROP_HUB_LEN / 2, cy, cz)
        p.ring(ring_center, RING_R, RING_W, RING_T, "aluminum")
        xr = cx + RING_STAY_LEN
        for k in range(4):
            a = math.pi / 4 + math.pi / 2 * k
            ca, sa = math.cos(a), math.sin(a)
            p_ring = (ring_center[0], cy + (RING_R + RING_T / 2) * ca, cz + (RING_R + RING_T / 2) * sa)
            p.beam(body_point(xr, a), p_ring, 0.032, 0.005, "aluminum", width_dir=(0, -sa, ca))
        props[name] = {"part": part_name, "xyz": [round(cx, 4), round(cy, 4), round(cz, 4)], "axis": axis}

    def pod_point(cy):
        return lambda x, a: Vector((x, cy + (pod_radius(x) - 0.012) * math.cos(a), POD_Z + (pod_radius(x) - 0.012) * math.sin(a)))

    # A clockwise propeller drives ahead turning about +x, a counterclockwise one about -x, so a positive joint velocity is always ahead.
    guard("lower", "abe_propeller_cw", [1, 0, 0], LH_TAIL_X, 0.0, LH_TAIL_Z, lambda x, a: lh_point(x, a, -0.012))
    guard("port", "abe_propeller_ccw", [-1, 0, 0], POD_TAIL_X, POD_Y, POD_Z, pod_point(POD_Y))
    guard("starboard", "abe_propeller_cw", [1, 0, 0], POD_TAIL_X, -POD_Y, POD_Z, pod_point(-POD_Y))

    return p.finish(), props


def build_propeller(name, hand):
    """Two-bladed propeller. Datum: on the spin axis, in the forward face of the hub; the hub and spinner extend aft.

    hand +1 is clockwise seen from astern (right-handed): turning positively about +x it drives ahead. hand -1 is its mirror image.
    """
    p = Part(name)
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
                # Blade along +z. Turning positively about +x it moves toward -y; with this sign the clockwise blade's face then pushes water aft.
                y = -hand * (u * math.cos(beta) - w * math.sin(beta))
                x = -L / 2 + u * math.sin(beta) + w * math.cos(beta)
                row.append(p.bm.verts.new(rot @ Vector((x, y, r))))
            rows.append(row)
        faces = p._faces(rows, "propeller")
        faces += [p.cap(rows[0], "propeller", flip=True), p.cap(rows[-1], "propeller")]
        p._outward(faces)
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


GLTF_TO_LINK = "0 0 0 1.5708 0 1.5708"   # the fixed rotation from glTF's axes onto a link's, which Gazebo does not apply itself


def write_sdf(props):
    """The static Gazebo model: the hull and the three propellers as visuals, nothing else."""
    lines = [
        '<?xml version="1.0"?>',
        "<!-- Generated by blender/abe/build_abe.py. Do not edit. ABE as a static, visual-only model: no collision, no inertia, no plugins. -->",
        '<sdf version="1.9">',
        '  <model name="abe">',
        "    <static>true</static>",
        '    <link name="base_link">',
        '      <visual name="abe_hull_visual">',
        f"        <pose>{GLTF_TO_LINK}</pose>",
        "        <geometry><mesh><uri>package://abe_description/meshes/abe_hull_visual.glb</uri></mesh></geometry>",
        "      </visual>",
        "    </link>",
    ]
    for name, d in props.items():
        x, y, z = d["xyz"]
        lines += [
            f'    <link name="propeller_{name}_link">',
            f"      <pose>{x} {y} {z} 0 0 0</pose>",
            f'      <visual name="propeller_{name}_visual">',
            f"        <pose>{GLTF_TO_LINK}</pose>",
            f"        <geometry><mesh><uri>package://abe_description/meshes/{d['part']}_visual.glb</uri></mesh></geometry>",
            "      </visual>",
            "    </link>",
        ]
    lines += ["  </model>", "</sdf>", ""]
    os.makedirs(SDF_DIR, exist_ok=True)
    with open(os.path.join(SDF_DIR, "model.sdf"), "w") as f:
        f.write("\n".join(lines))


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    hull, props = build_hull()
    prop_cw = build_propeller("abe_propeller_cw", 1)
    prop_ccw = build_propeller("abe_propeller_ccw", -1)

    os.makedirs(MESH_DIR, exist_ok=True)
    os.makedirs(CONFIG_DIR, exist_ok=True)
    export(hull, os.path.join(MESH_DIR, "abe_hull_visual.glb"))
    export(prop_cw, os.path.join(MESH_DIR, "abe_propeller_cw_visual.glb"))
    export(prop_ccw, os.path.join(MESH_DIR, "abe_propeller_ccw_visual.glb"))

    with open(os.path.join(CONFIG_DIR, "propellers.yaml"), "w") as f:
        f.write("# Generated by blender/abe/build_abe.py. Do not edit. Which propeller part sits where: datum position in base_link (meters) and the joint axis for which positive rotation drives ahead.\n")
        json.dump(props, f, indent=2)
        f.write("\n")

    write_sdf(props)

    for name, d in props.items():
        print("PROP", name, d)
    for o in (hull, prop_cw, prop_ccw):
        dims = o.dimensions
        print("PART", o.name, "tris", sum(len(pl.vertices) - 2 for pl in o.data.polygons), "size(blender xyz)", [round(v, 3) for v in dims])
    # Open showing the materials without needing a working GPU: Solid shading in Texture color mode. Material Preview compiles shaders, which stalls on software OpenGL.
    n_views = 0
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                for space in area.spaces:
                    if space.type == "VIEW_3D":
                        space.shading.type = "SOLID"
                        space.shading.color_type = "TEXTURE"   # image textures where a material has one, its viewport color otherwise
                        space.shading.light = "STUDIO"
                        n_views += 1
    print("VIEWS set to solid shading, texture color:", n_views)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "abe.blend"))


if __name__ == "__main__":
    main()
