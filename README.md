# model_gallery

Visual models of ocean vehicles, generated with Claude and Blender and delivered as glTF for ROS 2 and Gazebo.

Each vehicle starts as a commission, a short YAML file that says what the vehicle is, where its dimensions come from and where its origin sits. A Python script then builds the vehicle in Blender and exports one `.glb` per part, following the [Honu glTF Asset Profile](https://honurobotics.github.io/gltf-robotics/). The models are visual only: no sensors, no plugins, no dynamics, and joints only where something visibly moves.

## Vehicles

| Vehicle | Package | Moving parts |
|---|---|---|
| ABE, the Autonomous Benthic Explorer (WHOI, 1994 to 2010) | `abe_description`, `abe_gazebo` | three propellers |

## Layout

- `commissions/` holds one commission per vehicle.
- `blender/<vehicle>/` holds the build script, which is the authoring source, and a render script.
- `<vehicle>_description/` is the ROS 2 description package: meshes, URDF, RViz config and a display launch file.
- `<vehicle>_gazebo/` is the Gazebo package: a static model and a world to look at it in.
- `docs/<vehicle>/` holds the reference photographs, the renders and a Gazebo screenshot.

## Rebuilding a model

On the host, with Blender 5.3 on the path:

```bash
blender --background --factory-startup --python blender/abe/build_abe.py
cd abe_description/meshes
for part in abe_hull abe_propeller_cw abe_propeller_ccw; do
  gltf-manifest ../../commissions/commission-abe.yaml ${part}_visual.glb
done
```

The script also writes the propeller positions (`abe_description/config/propellers.yaml`), the static Gazebo model (`abe_gazebo/models/abe/model.sdf`) and `blender/abe/abe.blend`, which is not tracked, for looking at the result in Blender. It overwrites the `.glb` files, so the manifest step has to follow every build. `gltf-manifest` and `gltf-check` come from [gltf-robotics](https://github.com/HonuRobotics/gltf-robotics).

Renders of the exported files, from the viewpoints of the reference photographs:

```bash
blender --background --factory-startup --python blender/abe/render_abe.py
```

## Viewing in RViz

Inside the drydock container, after `colcon build --merge-install` from the workspace root:

```bash
ros2 launch abe_description display.launch.xml
```

## Viewing in Gazebo

Inside the drydock container, after the same build:

```bash
gz sim -r abe_static.sdf
```

The world opens on the view of `docs/abe/reference/abe_recovery_bow_small.jpg`; `docs/abe/gazebo/startup_view.png` shows what to expect.

## License

Apache-2.0, copyright 2026 Honu Robotics; see `LICENSE` and `NOTICE`.

The photographs under `docs/*/reference` and the Woods Hole Oceanographic Institution emblem are third-party material. They are not covered by this repository's license and remain the property of their owners; `NOTICE` has the details.
