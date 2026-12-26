# ArduPilot ROS2 ArUco Landing

![Gazebo with the drone above the ArUco marker, and the drone camera view with the marker outlined](docs/images/landing.png)

A simulated ArduPilot drone finds an ArUco marker with its down camera and lands on it. It uses ROS2 Humble, OpenCV, MAVROS, Gazebo Harmonic and ArduPilot's own precision landing.

In 10 simulated landings from different start points, the drone stopped 5.0 cm from the marker centre on average. The worst was 7.3 cm.

**The drone does not search an area.** You send it close to the marker, so that the marker is already in the camera image. If it is not, the drone hovers for 15 seconds and then lands where it is.

---

## What you need

- Ubuntu 22.04
- ArduPilot Copter 4.5.7: [SimToFly 1.3](https://simtofly.github.io/simtofly-guide/phase-1-simulation/1.3-ardupilot-sitl/)
- Gazebo Harmonic and the `ardupilot_gazebo` plugin: [SimToFly 1.5](https://simtofly.github.io/simtofly-guide/phase-1-simulation/1.5-gazebo-simulation/)
- ROS2 Humble and MAVROS: [SimToFly 2.1](https://simtofly.github.io/simtofly-guide/phase-2-ros2/2.1-ros2-installation/) and [2.2](https://simtofly.github.io/simtofly-guide/phase-2-ros2/2.2-mavros-setup/)

Install the camera bridge and the other packages:

```bash
sudo apt install ros-humble-ros-gzharmonic-bridge ros-humble-mavros-extras ros-humble-cv-bridge python3-opencv
```

**Note:** `ros-humble-ros-gz` is for the older Gazebo Fortress and conflicts with this bridge.

## Build

<!-- build -->
```bash
mkdir -p ~/aruco_ws/src
cd ~/aruco_ws/src
git clone https://github.com/sidharthmohannair/ardupilot-ros2-aruco-landing.git
cd ~/aruco_ws
source /opt/ros/humble/setup.bash
colcon build
```

## Run

**Terminal 1**, Gazebo:

<!-- gazebo -->
```bash
source ~/aruco_ws/install/setup.bash
SHARE=$(ros2 pkg prefix --share aruco_landing)
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$SHARE/models
gz sim -v4 -r $SHARE/worlds/aruco_landing.sdf
```

**Terminal 2**, ArduPilot:

<!-- ardupilot -->
```bash
cd ~/aruco_ws
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --add-param-file=$HOME/aruco_ws/src/ardupilot-ros2-aruco-landing/aruco_landing/config/precision_landing.parm
```

**Terminal 3**, camera bridge, MAVROS and marker detector:

<!-- launch -->
```bash
source ~/aruco_ws/install/setup.bash
ros2 launch aruco_landing aruco_landing.launch.py
```

**Terminal 4**, the flight:

<!-- fly -->
```bash
source ~/aruco_ws/install/setup.bash
ros2 run aruco_landing land_on_marker
```

The flight prints (times removed):

```
[INFO] [land_on_marker]: Mode GUIDED
[INFO] [land_on_marker]: Waiting for ArduPilot to be ready, about 45 seconds
[INFO] [land_on_marker]: Armed
[INFO] [land_on_marker]: Taking off to 5.0 m
[INFO] [land_on_marker]: Going to East=2.0 North=1.0
[INFO] [land_on_marker]: Marker visible, landing on it
[INFO] [land_on_marker]: Mode LAND
[INFO] [land_on_marker]: Landed and disarmed
```

`Landed and disarmed` after `Marker visible, landing on it` means it worked. In Gazebo the drone stands on the marker:

![The drone on the marker in Gazebo, and the terminal output of the flight](docs/images/landed.png)

To see the camera view from the first picture, run `ros2 run rqt_image_view rqt_image_view /marker/image`.

## Try another start point

The marker is 3 m east and 2 m north of the start. Pick a point where the camera can see it:

```bash
ros2 run aruco_landing land_on_marker --ros-args -p east:=4.3 -p north:=3.3 -p heading:=180 -p altitude:=5
```

| Parameter | Default | Meaning |
|---|---|---|
| `east`, `north` | 2, 1 | Where the drone goes before it looks for the marker, in metres |
| `altitude` | 5 | Flight height in metres. Tested from 4 to 6 |
| `heading` | 0 | Direction of the nose: 0 north, 90 east |
| `search_time` | 15 | Seconds to wait for the marker before a normal landing |

From 5 m the camera sees about 2.5 m to the front and back and 3.4 m to each side.

---

## How it works

![Block diagram: Gazebo sends the camera image to the marker detector, MAVROS passes the marker position to ArduPilot](docs/images/block_diagram.svg)

Green boxes are the two programs in this repo.

1. `marker_detector` finds the marker with OpenCV and works out its position from its known size, 0.5 m.
2. It sends that position to `/mavros/landing_target/raw`, about 15 times per second.
3. `land_on_marker` takes off, flies to the start point, checks that the marker is visible and switches to LAND.
4. ArduPilot steers to the marker while it descends.

One flight, step by step. Green is done by `land_on_marker`, red by ArduPilot:

![Flowchart: take off, look for the marker, land on it, and what happens when the marker is lost](docs/images/flowchart.svg)

Three settings matter:

- **The frame must be 12 (`BODY_FRD`).** Copter 4.5.7 ignores marker positions in any other frame, and the MAVROS default is `LOCAL_NED`.
- **`listen_lt: true`** in `config/mavros.yaml` makes MAVROS listen to the `raw` topic.
- **`PLND_TIMEOUT 1`** in `config/precision_landing.parm`. ArduPilot needs about 2 seconds to decide that the marker is lost, and then waits for `PLND_TIMEOUT` before it climbs. With 1, the climb starts about **3 seconds** after the marker disappears. With the default of 4 it is about 6 seconds, and the drone keeps descending at 0.5 m/s during that time. When it lost the marker at 3 m, it reached the ground before it could retry.

The camera model adds a camera to the Iris from `ardupilot_gazebo`. ArduPilot's `gazebo-iris` settings already include a simulated rangefinder, which the retry needs.

## When something goes wrong

| What happened | What the drone did in our test |
|---|---|
| Marker never visible | Hovered 15 seconds, then a normal landing |
| Marker disappeared at 3 m | Climbed and tried again, hovered 7 seconds, then landed straight down |
| Marker disappeared at 3 m and came back | Climbed, found it again and landed on it |
| Ctrl+C while arming, taking off, flying or landing | Switched to LAND |

MAVROS and ArduPilot also print these messages, and the flights still worked:

- `Time jump detected. Resetting time synchroniser.` at the start
- `PrecLand: Init Failed` when the marker is only seen for a moment on the way
- `PrecLand: Target Lost` just above the ground, where the marker no longer fits in the image

---

## Results

Ten landings, each in a fresh simulator:

| East (m) | North (m) | Height (m) | Heading | Error (cm) |
|---|---|---|---|---|
| 1.5 | 2 | 5 | 0 | 4.8 |
| 4.5 | 2 | 5 | 0 | 5.9 |
| 3 | 0.5 | 5 | 0 | 3.5 |
| 3 | 3.5 | 6 | 90 | 7.3 |
| 1.8 | 0.8 | 5 | 90 | 5.9 |
| 4.3 | 3.3 | 5 | 180 | 4.8 |
| 4.4 | 0.9 | 4 | 270 | 5.9 |
| 1.6 | 3.2 | 6 | 45 | 3.8 |
| 3.3 | 2.2 | 4 | 135 | 5.4 |
| 2.0 | 3.7 | 6 | 300 | 2.5 |

The error is the distance between the drone's centre and the marker's centre in Gazebo after landing.

**Tested with:** Ubuntu 22.04, ROS2 Humble, MAVROS 2.14.0, ArduPilot Copter 4.5.7, Gazebo Harmonic 8.15, OpenCV 4.5.4.

## Limits

- Simulation only. This has not been flown on a real drone.
- No wind in the simulation.
- The marker does not move.
- The drone does not search. The marker must be visible from the start point.
- Not tested: a crash of MAVROS or the detector during the landing.

## Author

[Sidharth Mohan Nair](https://github.com/sidharthmohannair)

Part of the [SimToFly](https://simtofly.github.io/simtofly-guide/) tutorial series.

## License

[MIT](LICENSE)
