# CrazySim obstacle maps (MuJoCo)

![forest, gates, layers, maze](preview.png)

Left to right: forest, gates, layers, maze.

| Map | Layout |
|---|---|
| `scene_forest.xml` | 18 full-height pillars, irregularly spaced |
| `scene_gates.xml` | 4 walls, each with one 0.7 x 0.7 m window at a different place and height |
| `scene_layers.xml` | walls to fly over and under, a tunnel, beams, steps, floating balls |
| `scene_maze.xml` | 5 x 5 cells of 1.2 m, walls 2 m tall |

CrazySim's built-in `scene_obstacles.xml` is the fifth map.

All maps are a 6 x 6 m room centred on the origin, with walls up to 3 m and no ceiling.
The drone spawns at (0, 0), which is kept clear. The maze (2 m) and gates (2.5 m) can be flown over,
so limit the flight height if the drone should go through them.

With several drones, the `obstacles` and `square` spawn layouts fit the forest, layers and maze maps, but **not
`scene_gates.xml`**: one of its walls stands at x = 1, on the spawn point (1, 0). Use one drone or other spawn points there.

## Use

With our launch (`free` = no extra obstacles, the default):

```bash
ros2 launch crazyflie_test bringup.launch.py mode:=crazysim map:=maze   # free | forest | gates | layers | maze
```

A new map file here needs one `colcon build --symlink-install --packages-select crazyflie_test`
and an entry in `MAPS` in `launch/bringup.launch.py`.

By hand, from CrazySim's `crazyflie-firmware` folder, with the map's **absolute** path:

```bash
bash tools/crazyflie-simulation/simulator_files/mujoco/launch/sitl_singleagent.sh -s /path/to/scene_maze.xml
```
