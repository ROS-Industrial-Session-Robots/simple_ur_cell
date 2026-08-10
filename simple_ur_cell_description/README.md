# simple_ur_cell_description

A minimal ROS 2 description of the embodied AI workcell containing:

- the embodied AI table;
- a Universal Robots arm (UR5e by default); and
- a Schunk EGP64 gripper mounted directly on the robot flange.

The package intentionally excludes the cameras, tool changer, tool rack,
additional end effectors, MoveIt configuration, controllers, and simulation
configuration from the full `embodied_ai_cell`.

## Dependencies

The description reuses models from these packages:

- `ur_description`
- `example_table_description`
- `schunk_gripper_description`

## View in RViz

Build and source the workspace, then run:

```bash
ros2 launch simple_ur_cell_description view_cell.launch.py
```

The robot model can be changed with the `ur_type` argument:

```bash
ros2 launch simple_ur_cell_description view_cell.launch.py ur_type:=ur10e
```

Supported values are `ur3`, `ur3e`, `ur5`, `ur5e`, `ur10`, `ur10e`, `ur16e`,
`ur20`, and `ur30`.

Select the Schunk EGU50 instead of the default EGP64 with:

```bash
ros2 launch simple_ur_cell_description view_cell.launch.py gripper_type:=egu50
```

The supported `gripper_type` values are `egu50` and `egp64`.

Rotate the selected gripper around the robot flange Z axis by specifying an
angle in radians:

```bash
ros2 launch simple_ur_cell_description view_cell.launch.py \
  gripper_type:=egu50 \
  gripper_rotation:=1.5708
```

The model-specific 90-degree alignment is applied after this flange rotation,
so `gripper_rotation` always refers to the flange Z axis.
