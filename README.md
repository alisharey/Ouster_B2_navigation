# Unitree B2 Ouster Navigation

ROS 2 Humble navigation for a Unitree B2 with an Ouster OS1. The supported
runtime is intentionally singular:

- Ouster SDK localization against a saved 3D PLY map
- a projected 2D occupancy map for Nav2 planning
- Nav2 MPPI with the `Omni` motion model
- live lidar obstacle marking and clearing
- Nav2 Collision Monitor
- a guarded bridge from Nav2 velocity commands to the B2 Sport API
- RViz delivered over VNC or browser-based noVNC through SSH

The Ouster SDK recorder creates both map inputs.

## Repository Layout

```text
b2_ouster_nav/   ROS 2 package, launch file, configuration, and scripts
setup/           dependency installer
lidar/data/      generated maps and recordings; ignored by Git
tools/           generated noVNC and Python runtimes; ignored by Git
```

## Requirements

- Ubuntu 22.04 and ROS 2 Humble on the B2 computer
- Unitree ROS 2 messages and setup at `/home/unitree/unitree_ros2/setup.sh`
- Ouster OS1 reachable from the B2 computer, default `192.168.123.66`
- Python 3.10
- an operator computer with SSH and either a browser or VNC client

Install dependencies and build on B2:

```bash
cd /home/unitree/Ouster_B2_navigation
./setup/install_dependencies.sh
source /opt/ros/humble/setup.bash
source /home/unitree/unitree_ros2/setup.sh
colcon build --symlink-install --packages-select b2_ouster_nav
source install/setup.bash
```

The installer stages Ouster SDK `0.16.2`, noVNC `1.7.0`, and websockify
`0.13.0` inside this checkout. It does not modify the Unitree SDK.

## SSH Access

For direct access to B2, configure an SSH alias on the operator computer:

```sshconfig
Host b2
    HostName 192.168.123.164
    User unitree
```

When B2 is only reachable through the Jetson:

```sshconfig
Host b2-jetson
    HostName 10.180.68.244
    User netbot

Host b2
    HostName 192.168.123.164
    User unitree
    ProxyJump b2-jetson
```

Install SSH keys with `ssh-copy-id b2-jetson` and `ssh-copy-id b2`. Do not put
passwords or private keys in this repository.

## Record The First Map

Keep people and movable objects out of the mapping area. On B2:

```bash
ssh b2
cd /home/unitree/Ouster_B2_navigation
./b2_ouster_nav/scripts/record_map.sh
```

Open the mapping screen using one of the SSH forwarding methods below. Move the
B2 manually through the area. When finished, close the Ouster visualizer window
inside the remote desktop. Closing the browser tab or pressing `Ctrl-C` does not
finish the recording cleanly.

After the window closes, the workflow automatically:

1. flushes the full SLAM OSF;
2. exports the full PLY used by localization;
3. projects the PLY into a Nav2 PGM/YAML map;
4. backs up the previous active-map manifest, if one exists;
5. atomically selects the new map;
6. starts navigation and validates localization;
7. enables motion commands only after validation succeeds.

Monitor conversion and activation with:

```bash
ssh b2 'journalctl --user -u b2-map-record.service -f'
```

## Start Navigation

On B2:

```bash
ssh b2
cd /home/unitree/Ouster_B2_navigation
./b2_ouster_nav/scripts/start_navigation.sh
```

This starts the selected map, Ouster localization, Nav2 MPPI, costmaps,
Collision Monitor, RViz/noVNC, and the B2 command bridge. It waits for a stable,
in-bounds localization result before enabling the bridge.

Use RViz's **2D Goal Pose** tool to command the robot. Confirm localization by
checking the live `map -> base_link` transform and alignment between the live
cloud, robot model, and saved map.

## View Through SSH

The robot listens only on localhost. The UI is never exposed directly to the
robot network.

Browser/noVNC, recommended:

```bash
ssh -N -L 6080:127.0.0.1:6080 b2
```

Open:

```text
http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=scale
```

Native VNC client:

```bash
ssh -N -L 5901:127.0.0.1:5901 b2
```

Connect the VNC client to `127.0.0.1:5901`. The same commands work from any
operator computer with the `b2` SSH alias. Without an SSH config, use:

```bash
ssh -N -L 6080:127.0.0.1:6080 \
  -J netbot@10.180.68.244 unitree@192.168.123.164
```

## Map Conversion

The PLY localization map is never sampled or height-filtered. Only the 2D Nav2
map is projected using these fixed values:

```text
Resolution:                    0.05 m/cell
Occupied height band:          0.50 to 0.80 m
Observed-free/floor band:     -1.20 to -0.25 m
Minimum points per cell:       1
Baked inflation:               0 cells
```

The B2 footprint and inflation are applied at runtime. RViz displays every
eighth PLY point to keep the remote desktop responsive; localization still uses
the complete PLY. The mapping preview displays 10% of points, but the OSF and
exported PLY remain complete.

Generated files are under `lidar/data/`. The selected map is recorded in
`lidar/data/active_map.env`.

To restore a previous map, choose a manifest from `lidar/data/map_backups/`,
copy it to `lidar/data/active_map.env`, and run
`./b2_ouster_nav/scripts/start_navigation.sh`.

## MPPI Motion

The controller configuration is `b2_ouster_nav/config/nav2.yaml`:

```text
Controller:       nav2_mppi_controller::MPPIController
Motion model:     Omni
Forward limit:    0.40 m/s
Reverse limit:    0.10 m/s
Lateral limit:    0.15 m/s
Yaw limit:        0.50 rad/s
```

`PathAngleCritic` and `PreferForwardCritic` bias normal travel toward forward
body motion while retaining limited lateral motion for alignment and obstacle
avoidance.

Set a different sensor address for either workflow with
`SENSOR_HOSTNAME=<hostname-or-ip>` before the script command.

## Status And Safety

```bash
cd /home/unitree/Ouster_B2_navigation
./b2_ouster_nav/scripts/status.sh
./b2_ouster_nav/scripts/send_enable.sh
./b2_ouster_nav/scripts/send_disable.sh
./b2_ouster_nav/scripts/send_estop.sh true
./b2_ouster_nav/scripts/send_estop.sh false
./b2_ouster_nav/scripts/stop_navigation.sh
```

`STALE_CMD` is the normal idle status: the bridge is enabled but has no current
Nav2 velocity command. `DISABLED` means motion commands are blocked.

Before sending a goal, verify that the map and live cloud align and that these
nodes report `active`:

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /collision_monitor
ros2 run tf2_ros tf2_echo map base_link
```

## License

Apache-2.0. See `LICENSE`.
