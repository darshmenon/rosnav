# Husky meshes

`visual/base_link.stl`, `top_chassis.stl`, `bumper.stl`, `top_plate.stl` are
a flattened, sensor-free export of Clearpath's `husky_description` chassis
meshes, used by `urdf/robot_core_husky.xacro`. Downloaded as static assets —
this repo has no git submodule or remote pointing at that project.

## License

BSD-3-Clause, Copyright (c) Clearpath Robotics, Inc. Full text: see `LICENSE`
in this directory.

## Format note

The `.stl` files are converted from the original `.glb` exports (kept alongside) with the glTF Y-up
axis rotated to Z-up. The `.glb` files rendered as nothing in Gazebo Harmonic and cannot be loaded by
RViz at all, so the URDF references the `.stl` versions (same as the MiR100 skin). Colour comes from
the URDF `<material>`.
