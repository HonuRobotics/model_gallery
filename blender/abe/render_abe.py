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

"""Render the delivered ABE parts, assembled, from the views of the reference photographs.

    blender --background --factory-startup --python blender/abe/render_abe.py

Imports the exported .glb files (not the authoring scene), places a propeller at each entry of abe_description/config/propellers.yaml and writes PNGs to docs/abe/renders/. The camera positions are given in the robot convention: x forward, y left, z up.
"""

import json
import math
import os

import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
MESH = os.path.join(REPO, "abe_description", "meshes")
OUT = os.path.join(REPO, "docs", "abe", "renders")

VIEWS = {
    # name: (camera position, look-at point, focal length mm)
    "starboard_quarter": ((-4.2, -4.6, 0.2), (0.0, 0.0, 0.5), 50),
    "port_bow": ((4.6, 3.6, 2.2), (0.0, 0.0, 0.45), 50),
    "side_starboard": ((0.0, -7.5, 0.5), (0.0, 0.0, 0.5), 60),
    "front": ((7.5, 0.0, 0.5), (0.0, 0.0, 0.5), 60),
    "top": ((0.0, 0.0, 8.5), (0.0, 0.0, 0.5), 60),
    "stern_closeup": ((-2.6, -1.3, 1.5), (-1.0, 0.0, 0.6), 40),
    "bay_closeup": ((0.9, -2.6, -0.5), (0.0, 0.0, 0.3), 45),
    "sticker_closeup": ((1.5, 1.9, 1.2), (0.55, 0.6, 1.0), 60),
    "above_port_quarter": ((-3.0, 3.2, 3.6), (0.0, 0.0, 0.6), 50),
}


def B(x, y, z):
    return Vector((y, -x, z))


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene

    bpy.ops.import_scene.gltf(filepath=os.path.join(MESH, "abe_hull_visual.glb"))
    with open(os.path.join(REPO, "abe_description", "config", "propellers.yaml")) as f:
        props = json.loads("".join(line for line in f if not line.startswith("#")))
    for i, (name, d) in enumerate(props.items()):
        bpy.ops.import_scene.gltf(filepath=os.path.join(MESH, d["part"] + "_visual.glb"))
        obj = bpy.context.selected_objects[0]
        obj.location = B(*d["xyz"])
        obj.rotation_mode = "XYZ"
        obj.rotation_euler = (0, math.radians(35 + 50 * i), 0)   # spin about the shaft, which is Blender's Y

    world = bpy.data.worlds.new("sky")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.45, 0.62, 0.85, 1.0)
    bg.inputs[1].default_value = 0.9

    sun = bpy.data.lights.new("sun", "SUN")
    sun.energy = 3.5
    sun.angle = math.radians(3)
    so = bpy.data.objects.new("sun", sun)
    scene.collection.objects.link(so)
    so.rotation_euler = (math.radians(50), 0, math.radians(200))

    cam = bpy.data.cameras.new("cam")
    co = bpy.data.objects.new("cam", cam)
    scene.collection.objects.link(co)
    scene.camera = co

    scene.render.engine = "CYCLES"
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 800
    scene.view_settings.view_transform = "Standard"

    os.makedirs(OUT, exist_ok=True)
    only = os.environ.get("ABE_VIEWS")
    for name, (pos, target, lens) in VIEWS.items():
        if only and name not in only.split(","):
            continue
        cam.lens = lens
        co.location = B(*pos)
        direction = B(*target) - co.location
        co.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(OUT, name + ".png")
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
