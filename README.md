# maritime_gallery

Visual models of ocean vehicles, generated with Claude and Blender and delivered as glTF for ROS 2 and Gazebo.

Each vehicle starts as a commission, a short YAML file that says what the vehicle is, where its dimensions come from and where its origin sits. A Python script then builds the vehicle in Blender and exports one `.glb` per part, following the [Honu glTF Asset Profile](https://honurobotics.github.io/gltf-robotics/). The models are visual only: no sensors, no plugins, no dynamics, and joints only where something visibly moves.

## Vehicles

| Vehicle | Package | Moving parts |
|---|---|---|
| ABE, the Autonomous Benthic Explorer (WHOI, 1994 to 2010) | `abe_description` | three propellers |

## Layout

- `commissions/` holds one commission per vehicle.
- `blender/<vehicle>/` holds the build script, which is the authoring source, and a render script.
- `<vehicle>_description/` is the ROS 2 package: meshes, URDF, RViz config and a display launch file.
- `docs/<vehicle>/` holds the reference photographs and the renders.

## Rebuilding a model

On the host, with Blender 5.3 on the path:

```bash
blender --background --factory-startup --python blender/abe/build_abe.py
cd abe_description/meshes
gltf-manifest ../../commissions/commission-abe.yaml abe_hull_visual.glb
gltf-manifest ../../commissions/commission-abe.yaml abe_propeller_visual.glb
```

The script also writes `blender/abe/abe.blend`, which is not tracked, for looking at the result in Blender. `gltf-manifest` and `gltf-check` come from [gltf-robotics](https://github.com/HonuRobotics/gltf-robotics).

Renders of the exported files, from the viewpoints of the reference photographs:

```bash
blender --background --factory-startup --python blender/abe/render_abe.py
```

## Viewing in RViz

Inside the drydock container, after `colcon build --merge-install` from the workspace root:

```bash
ros2 launch abe_description display.launch.xml
```

## Reference photographs

The photographs under `docs/*/reference` are third-party material kept for the modeler. They are not covered by this repository's license and have to be cleared or removed before the repository is published.
