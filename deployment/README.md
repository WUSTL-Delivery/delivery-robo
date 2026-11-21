# Deployment — the robot Pi

The robot's compute is a Raspberry Pi 5, hostname `delivery`, user `delivery`,
running **ROS 2 Jazzy** installed natively at `/opt/ros/jazzy`. The repo is
cloned at `~/delivery-robo`.

## Connecting

```sh
ssh delivery@delivery.local     # mDNS; use the IP if .local doesn't resolve
```

On the dev LAN the Pi has been at `192.168.1.59` (DHCP, so check the router if that fails).

(Ask a team member for the password / current WiFi. The Pi joins WiFi via
`wpa_supplicant.conf` in the home directory.)

## What runs at boot

`deployment/startup.sh`, run as a systemd service (`robot.service`). On every
start it:

1. `git fetch` + fast-forward to `origin/main` (20 s timeout — skipped when
   offline, refused if someone edited files directly on the Pi so local
   changes are never clobbered);
2. rebuilds `ros2_ws` with colcon **only if** the repo moved or there is no
   install yet (build failure falls back to the previous install);
3. reads `deployment/robot_config.yaml`, logs a WARNING if `/dev/motor` or
   `/dev/rplidar` is missing or the udev rules behind them are not installed
   ([Motor-controller board](#motor-controller-board-devmotor-udev-symlink)), and launches
   `ros2 launch my_bringup master_launch.py mode:=<mode> sim:=<sim> nav2:=<nav2> nav2_sources:=<nav2_sources> lidar:=<lidar> realsense:=<realsense> obstacle_guard:=<obstacle_guard>`.

So the normal deploy flow is: **merge to `main`, then reboot the robot** (or
`sudo systemctl restart robot.service`). No hand-building on the Pi.

## Robot config (`deployment/robot_config.yaml`)

```yaml
mode: teleop        # teleop | autonomous | autonomy
sim: false          # laptop testing only, see "Testing with the sim" below
nav2: false         # mode: autonomy only: Nav2 local planning (true | false)
nav2_sources: auto # with nav2: true: costmap scans (auto | fused | separate | lidar | none)
lidar: true         # every mode except sim: RPLidar C1 driver + watchdog (true | false)
realsense: true     # every mode except sim: Intel RealSense depth camera driver (true | false)
obstacle_guard: true # mode: autonomy only (TDM-52): twist_mux lock while lidar+realsense are both silent
robot_id: robo-1    # name shown on the robo-web dashboard
api_url: https://robo-web-ebon.vercel.app   # robo-web base URL (no trailing slash)
# ros_domain_id: 42 # optional: DDS domain for every node started at boot
```

- `teleop` — wired joystick: `joy_node` + `joystick_control/joystick_node`
  (the setup verified working on the Pi).
- `autonomous` — sensor stack only: RTK GPS + NTRIP (`ublox_dgnss`), IMU. Nothing drives.
- `autonomy` — the full stack: sensors, `hardware_bringup` drive chain (joystick →
  `twist_mux` → `arduino_bridge` → Arduino) and the `delivery-autonomy` nodes (GPS datum,
  EKF, OSM planner, MPPI controller). The joystick overrides the controller whenever its
  enable button is held. See [Autonomy mode](#autonomy-mode) below.

The committed file is the default for every Pi. To change the mode on one
robot without a git commit (a local edit to a tracked file would block the
boot-time `git pull`), copy it to `deployment/robot_config.local.yaml`
(gitignored) — that file wins when present. `ROBOT_CONFIG=/path/to.yaml`
overrides both. Unknown/missing mode falls back to `teleop`.

- `nav2` — `true` adds Nav2 local planning to `mode: autonomy` (master_launch.py `nav2:=true`):
  boundary-map costmap + `planner_server` + `local_planner` driving the MPPI controller, with goals
  on `/goal_pose` or `/nav/goal_node`; it also turns on the controller's costmap (`use_costmap`).
  Needs the apt Nav2 packages (`deployment/install_deps.sh`). Missing or unknown values fall back
  to `false` (an unknown value logs a warning); `nav2: true` with another mode logs a warning and
  is ignored. See `ros2_ws/src/hardware_bringup/README.md`, "Nav2 local planning".

- `nav2_sources` — which scans Nav2's costmap reads with `nav2: true` (master_launch.py
  `nav2_sources:=`): `auto` (default; `fused` on the robot, `lidar` in the sim), `fused`,
  `separate`, `lidar`, or `none`. **`none`** feeds Nav2 no lidar or depth-camera scans: the
  costmap is the boundary map only, so the robot follows Nav2's turning-radius-feasible paths but
  avoids no obstacles. Use it to test navigation before obstacle avoidance. It does not stop the
  sensor drivers (`lidar`, `realsense`) and does not disable `obstacle_guard`, which still needs
  one of the two publishing. Missing = `auto`; an unknown value logs a warning and uses `auto`.
  See `ros2_ws/src/hardware_bringup/README.md`, "Running".

- `lidar` — `false` skips the RPLidar C1 driver, its hot-plug watchdog and `/scan_filtered`
  (master_launch.py `lidar:=false`): no lidar plugged in, or `mode: autonomy` without Nav2/the
  costmap needing it. In `mode: autonomy`, `obstacle_guard` still blocks driving (joystick still
  works) unless the RealSense depth camera (`/camera/scan`) is publishing; set `obstacle_guard:
  false` too if that camera is also off.

- `realsense` — `false` skips the Intel RealSense depth camera driver (`/camera/color`,
  `/camera/depth`, `/camera/scan`) and `depth_obstacles` (master_launch.py `realsense:=false`): no
  camera plugged in, or not needed. In `mode: autonomy`, `obstacle_guard` still blocks driving
  (joystick still works) unless the lidar is publishing; set `obstacle_guard: false` too if the
  lidar is also off.

- `obstacle_guard` — `false` (master_launch.py `obstacle_guard:=false`, TDM-52) disables the
  `mode: autonomy` twist_mux lock that blocks driving while both `lidar` and `realsense` are
  silent: it runs but never locks, and logs an error every 30 s as a reminder. **`lidar: false`
  and `realsense: false` alone do not disable the lock** — they just guarantee it engages (both
  scans permanently silent), so set `obstacle_guard: false` too for bench work without sensors.
  `master_launch.py sensors:=false` is a launch-time-only shortcut that forces `lidar`,
  `realsense` and `obstacle_guard` off together, independent of `nav2`; it is not a
  `robot_config.yaml` key.

The same switch works by hand:
`ros2 launch my_bringup master_launch.py mode:=autonomous`.

- `robot_id` / `api_url` — identity and endpoint for the status heartbeat
  (see below). Fill in `api_url` with the Vercel URL of `../robo-web`.

## Autonomy mode

`mode: autonomy` runs `../plans/autonomy-hardware-integration.md`. What runs, in
`ros2_ws/src/hardware_bringup` (read its `README.md` before the first drive; it has the bench
checklist and the calibration procedure):

| Node | Package | Role |
|---|---|---|
| `arduino_bridge` | hardware_bringup | only owner of the Arduino serial port: `/cmd_vel_out` → motor/servo, encoder → `/odom`, 0.5 s watchdog |
| `joy_node` + `joy_to_cmdvel` | joy, hardware_bringup | joystick → `/cmd_vel_joy` while the enable button is held |
| `twist_mux` | twist_mux (apt) | joystick (priority 100) over controller (10) → `/cmd_vel_out`; lock `obstacle_sensors` (50) |
| `obstacle_guard` | hardware_bringup | no lidar and no depth-camera scan for 1 s → locks twist_mux: the controller is blocked, the joystick still drives (TDM-52; one sensor missing keeps driving) |
| `scan_fusion` | my_bringup | with `nav2: true`: `/scan_filtered` + `/camera/scan` → `/scan_fused` for the costmap; either sensor alone keeps it going |
| `gps_datum_tf` | hardware_bringup | gates `/fix` → `/gps/fix`, publishes `map→odom` from the first fix |
| `state_estimation`, `global_planning_server`, `controller_server` | autonomy (submodule) | the delivery-autonomy EKF, planner and MPPI controller with hardware parameters |
| `imu_publisher`, ublox + NTRIP | imu_package, ublox_dgnss | as in `autonomous` |

One-time setup on the Pi (as `delivery`):

```sh
cd ~/delivery-robo && git pull && git submodule update --init      # startup.sh also does this
deployment/install_deps.sh                                          # pinned pip set, then rosdep
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-ignore simulation
source install/setup.bash && ros2 run hardware_bringup bench_mppi   # MPPI must fit the 100 ms control tick
ros2 launch hardware_bringup autonomy_real.launch.py                # warm the OSM cache; Ctrl-C after "Path Planning Action Server is ready."
```

The submodule is pinned to delivery-autonomy's `dev` branch (commit `50fb7ff`), which is on the
submodule's remote (TDM-35); see `hardware_bringup/README.md`, "delivery-autonomy version".
Since TDM-43 that controller stops at the end of the path instead of driving on past the goal,
and since 50fb7ff the planner starts each route from the latest GPS fix, so it will not plan
until the GPS has a fresh fix.

`install_deps.sh` first pip-installs `requirements.lock` (every version and hash
pinned) into `~/.local` with `--break-system-packages` (PEP 668), then runs `rosdep install`
over `ros2_ws/src`, so every dependency declared in a `package.xml` is installed. Keys missing
from the public rosdep index (pip-only drivers) are defined in `deployment/rosdep.yaml`. Run it
after the submodule update: `hardware_bringup` depends on `shared_types` from delivery-autonomy,
which rosdep only finds in the checkout. Current
`jax` needs numpy 2, so the whole numeric stack (numpy, scipy, pandas, shapely, pyproj,
geopandas, osmnx) comes from pip as one consistent set; the apt copies stay installed for ROS
but are shadowed for this user. Apt-built extensions such as `python3-opencv` stop importing
under numpy 2; nothing in `ros2_ws` uses them.

Adding a dependency: declare it in the package's `package.xml`. If it is pip-only, also add it
to `requirements.txt`, regenerate the lock (command in its header), and add a key to
`rosdep.yaml`.

The planner downloads the OSM footway graph from Overpass on every start and caches it in
`~/.cache/delivery_autonomy/cache` (the launch sets that as its working directory). Start it
once while online; afterwards it starts from the cache.

Datum rule: the EKF's `odom` origin and the `map→odom` transform both come from the first GPS
fix the EKF receives, so **start (and restart) the stack with the robot stationary**.

### Testing with the sim (laptop)

`sim: true` (with `mode: autonomy`) runs the same boot path with delivery-autonomy's Gazebo sim in
place of the robot: `startup.sh` also builds the `simulation` package, and `master_launch.py`
starts `run_simulator.sh` (Gazebo + robot spawn + `ros_gz_bridge`) and `simulation.launch.py`
(robot state publisher, ground truth, RViz) instead of the sensors and the drive chain. The
autonomy nodes come from the same `autonomy_real.launch.py` as on the robot, with sim time, the
sim's `/gps/fix`, `/imu/data` and `/odom`, the controller on the sim's `/cmd_vel` with the
robot's `controller_server` values from `hardware.yaml` (but the Gazebo car's wheelbase and
steering limit, not the robot's), and `gps_datum_tf` in its `local_enu`
mode: it gates the sim's `/gps/fix` and publishes `map→odom` from the first fix the EKF takes, as
that fix's Gazebo world position. No joystick, `twist_mux` or bridge. With `nav2: false` (the
default) the controller runs without the costmap (`use_costmap` false). To test with Nav2, set
`nav2: true` in the sim config (or start `master_launch.py` by hand with `nav2:=true`) next to a
Jazzy terminal running Nav2 (`hardware_bringup/README.md`, "Sim recipe"): the Lyrical sim shell
has no Nav2 packages, so `master_launch.py` logs and skips its own Nav2 and only sets
`use_costmap`.

Gazebo and the autonomy Python deps come from delivery-autonomy's Nix flake, not from
`/opt/ros/jazzy`, so run the boot script inside its devshell with `ROS_SETUP=` (use the ROS
already in the environment). Use a clone of this repo that is not your Jazzy workspace (the
build goes to its `ros2_ws/install`), and a config outside git:

```sh
cat > /tmp/sim.yaml <<'EOF'
mode: autonomy
sim: true
ros_domain_id: 57              # keep the sim off everyone else's domain
robot_id: laptop-sim
api_url: http://127.0.0.1:9    # don't report the laptop to the robo-web dashboard
EOF
cd ~/coding-projects/delivery-autonomy && nix develop --command \
  nix run --impure github:nix-community/nixGL#nixGLIntel -- env ROS_SETUP= \
  REPO=<clone> BRANCH=<branch> ROBOT_CONFIG=/tmp/sim.yaml QT_QPA_PLATFORM=xcb \
  <clone>/deployment/startup.sh              # HEADLESS=1 hides the Gazebo window
```

`nixGLIntel` (nixGL's Mesa wrapper; it covers AMD too) is only for non-NixOS hosts such as
Ubuntu/Pop!_OS: without it the Nix-built Gazebo and RViz find no GL driver (`Unable to create
glx fbconfig`), and Gazebo segfaults as soon as the robot's camera and lidar start rendering.

Then, in another `nix develop` shell with `ROS_DOMAIN_ID=57` and `<clone>/ros2_ws/install`
sourced, send a goal with a node id from the planner's `Sample Node IDs for testing:` line:
`python3 <clone>/ros2_ws/src/delivery-autonomy/src/autonomy/autonomy/behavior.py <node_id>`.

### NTRIP credentials

`master_launch.py` still carries the historical caster settings as defaults (they are in git
history; rotate the password). To use new credentials without a commit, create the gitignored
`deployment/ntrip.local.yaml`:

```yaml
host: 168.166.125.30
port: 2101
mountpoint: RTX_RTCM34
username: <user>
password: <password>
use_https: false
send_gga: true      # RTX_RTCM34 is a network RTK (VRS) stream: no GGA, no corrections
fix_topic: /fix
```

`RTX_RTCM34` is a MoDOT network RTK (VRS) mountpoint. The caster accepts the login but sends
no RTCM until the rover reports its position in a GGA sentence, so `send_gga` must stay on
(the ntrip client takes the position from `/fix`). To check corrections are flowing:
`ros2 topic echo /ubx_rxm_rtcm --once` (messages arrive, `msg_used: 2`) and
`ros2 topic echo /ubx_nav_status --once` shows `diff_soln: true`; `/fix` then reports
`status.status: 1`. The ntrip client logs `sending GGA to caster: $GPGGA,...` followed by
`receiving RTCM from mountpoint 'RTX_RTCM34'`.

Any key left out keeps the committed default.

## Status heartbeat (robo-web)

The robot reports itself to the `robo-web` dashboard (separate repo,
`../robo-web`, deployed on Vercel) so nobody has to hunt for IPs at a demo.
Two things send it:

1. **`startup.sh`** fires a fire-and-forget `curl -m 5` POST at the very top
   (`state: booting`, `stage: startup.sh`) and again right before the launch
   (`stage: launching`) — so the robot shows up on the dashboard seconds after
   power-on, long before ROS is up. Unreachable API = 5 s lost, nothing else.
2. **`my_bringup/heartbeat_node`** (`ros2_ws/src/my_bringup/my_bringup/heartbeat_node.py`),
   started by `master_launch.py` in every mode with `respawn=True`. Every
   `interval_s` (5 s) it POSTs a full status; network errors are logged
   (throttled to one warning / 30 s) and never crash the node.
   `state` is `booting` until the node has been up one interval and sees at
   least one other ROS node, then it becomes the mode (`teleop`/`autonomous`).

By hand:

```sh
ros2 run my_bringup heartbeat_node --ros-args -p api_url:=https://x.vercel.app -p robot_id:=robo-1
ros2 launch my_bringup master_launch.py mode:=teleop robot_id:=robo-1 api_url:=https://x.vercel.app
```

### API contract

- `POST <api_url>/api/heartbeat` — JSON body; the server upserts the robot by
  `id` and stamps `last_seen`. All fields except `id` are optional:

  ```json
  {
    "id": "robo-1",
    "state": "booting | teleop | autonomous",
    "mode": "teleop",
    "stage": "startup.sh | launching | ros",
    "hostname": "delivery",
    "ips": ["10.0.0.12"],
    "uptime_s": 83.4,
    "git_sha": "0356c3e",
    "ros_distro": "jazzy",
    "ros_nodes": ["joy_node", "control_node"],
    "ros_topics": ["/joy", "/cmd_vel"],
    "cpu_temp_c": 51.0,
    "load_avg": [0.5, 0.4, 0.3],
    "last_joy_age_s": 0.3,
    "last_cmd_vel": {"linear_x": 0.2, "angular_z": 0.0},
    "heartbeat_seq": 42,
    "ts": 1787943000.0
  }
  ```

- `POST <api_url>/api/status` — `{"id": "robo-1", "state": "dead"}`; used by the
  dashboard itself to mark a robot dead after 20 s without a heartbeat
  (Vercel has no free long-running timers, so the browser does it).
- `GET <api_url>/api/robots` — list of every known robot with its last
  payload and `last_seen`.

## Installing / re-wiring the service on the Pi

```sh
cd ~/delivery-robo && git pull
chmod +x deployment/startup.sh
sudo cp deployment/robot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now robot.service
```

Checking on it:

```sh
systemctl status robot.service          # running? enabled?
systemctl is-enabled robot.service      # "enabled" = starts on boot
journalctl -u robot.service -f          # live logs (launch output goes here)
```

Each run overwrites `~/.local/state/delivery-robo/latest-startup.log`, so the
file always contains output from the latest startup:

```sh
tail -F ~/.local/state/delivery-robo/latest-startup.log
cat ~/.local/state/delivery-robo/latest-startup.log   # share this when debugging
```

The log captures stdout and stderr from Git, colcon, ROS setup files, and the
ROS launch, while keeping output in the terminal and journal. Timestamped
stage markers and command exit codes show the repository state, fetch/merge
results (including fetch timeouts), build decisions, config parsing, setup
results, and heartbeat HTTP errors. Logging starts before fetching so failures
to locate the repo are recorded too. The script hands off to ROS with `exec`;
ROS output continues in the log, and systemd records its eventual exit status.

Set `ROBOT_LOG_DIR=/path/to/logs` to choose another directory (use a systemd
environment override when running as a service). If the log directory cannot
be written, startup prints a warning and continues with console/journal output.
Timestamped logs created by older versions are left in place; new runs reuse
`latest-startup.log` without creating additional files.

## History

The script that was found running on the Pi (uncommitted, ~/startup.sh)
was:

```bash
#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/delivery-robo/ros2_ws/install/setup.bash
ros2 launch my_bringup master_launch.py
# ros2 run joystick_control joystick_node &
#ros2 run joy joy_node &
```

`deployment/startup.sh` supersedes it (same launch, plus pull-and-rebuild).
When switching to the service, remove the old wiring for `~/startup.sh` so it
doesn't start twice.

## Pi setup notes (not yet automated)

Things the Pi needs that no script installs yet — verify when reimaging:

- serial ports: `sudo deployment/udev/install_udev.sh` once per Pi. The motor-controller
  board and the RPLidar C1 are both `/dev/ttyUSBn` and swap numbers with plug order, so the
  nodes open them only as `/dev/motor` and `/dev/rplidar` (sections below), never a raw
  `/dev/ttyUSBn`. The u-blox GPS is `ttyACM0`.
- user groups: `dialout` (serial), `i2c`
- `rplidar_sdk` is checked out at `~/rplidar_sdk` (lidar not yet wired into
  any launch)
- stray copies exist in the home dir (`~/relivery-robo-old`, a loose
  `~/build`/`~/install`) — do not source those by accident

## WiFi: hotspot first, wustl-guest fallback

`deployment/wifi/` sets wlan0 up with `wpa_supplicant@wlan0` (priority-ordered
SSIDs) + `systemd-networkd` DHCP. The hotspot has `priority=10`, `wustl-guest-2.0`
`priority=1` (lab wifi `wurc5` at 5), so the Pi joins the hotspot whenever it's in range and drops to
wustl-guest otherwise (and switches back when the hotspot returns). One-time
install on the Pi:

```sh
HOTSPOT_SSID='<ssid>' HOTSPOT_PSK='<password>' sudo -E deployment/wifi/install.sh
```

## RPLidar C1 (`/dev/rplidar` udev symlink)

The SLAMTEC RPLidar C1 (USB-C to USB into the Pi) is a CP2102 USB-serial
device (`10c4:ea60`, 460800 baud). `deployment/udev/99-rplidar.rules` gives
it a stable `/dev/rplidar` symlink, so the `sllidar_ros2` driver never has to
guess which `/dev/ttyUSBn` it got. The link appears on plug-in and vanishes
on unplug — no reboot needed.

Install (one-time per Pi, idempotent — re-run after editing the rule):

```sh
cd ~/delivery-robo
sudo deployment/udev/install_udev.sh
```

It copies the rules (lidar, motor board, RealSense) to `/etc/udev/rules.d/`, runs
`udevadm control --reload-rules` + `udevadm trigger`, and adds `delivery`
to `dialout` (effective after re-login/reboot; the rule also sets
`MODE=0666` so the port opens before that).

Verify:

```sh
ls -l /dev/rplidar            # -> lrwxrwxrwx ... /dev/rplidar -> ttyUSB0
udevadm info -q symlink -n /dev/ttyUSB0   # should list "rplidar"
# unplug the C1: /dev/rplidar must disappear
```

### Pinning to the C1's serial (do this if any other CP2102 is attached)

The default rule matches **any** CP2102. The IMU (BNO08x) is on I2C, the
u-blox GPS enumerates as `ttyACM*`, and the motor-controller board is a WCH
CH340 (`1a86`, [`/dev/motor`](#motor-controller-board-devmotor-udev-symlink)),
so none of them collides. A CP2102 board added later (common on ESP32 boards)
would also get `/dev/rplidar`. Check with `lsusb` (look for more than one
`10c4:ea60`). If so, pin the rule:

1. Plug in only the C1, then read its serial:
   ```sh
   udevadm info -a -n /dev/ttyUSB0 | grep -m1 'ATTRS{serial}'
   ```
2. In `deployment/udev/99-rplidar.rules`, comment out RULE A, uncomment
   RULE B and replace `REPLACE_WITH_C1_SERIAL` with that value.
3. `sudo deployment/udev/install_udev.sh`, plug the other board back in, and
   confirm `ls -l /dev/rplidar` still points at the C1's tty.

## Motor-controller board (`/dev/motor` udev symlink)

The motor-controller board (the Arduino behind the drive motor, steering
servo and wheel encoder; 57600 baud) is a WCH CH340-family USB-serial device,
vendor `1a86`. On the Pi it is
`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`. Like the C1 it is a
`/dev/ttyUSBn`, and plug order decides which of the two gets `ttyUSB0`. Teleop
and autonomy used to open `/dev/ttyUSB0`, so with the C1 enumerated first they
wrote motor commands into the lidar. On the Oct 24 Pi test an Arduino write
timed out in the same second the lidar dropped, and later `arduino_bridge`
read failures ("multiple access on port?") ran alongside sllidar timeouts.
`deployment/udev/99-motor.rules` gives the board `/dev/motor`, and everything
that talks to it opens only that:

| Node | Mode | Parameter | Set in |
|---|---|---|---|
| `joystick_control` `joystick_node` | teleop | `device` | `my_bringup/launch/master_launch.py`; the node's default is `/dev/motor` too |
| `hardware_bringup` `arduino_bridge` | autonomy | `port` | `hardware_bringup/config/hardware.yaml`; `drive.launch.py port:=` overrides it |
| `wheel_encoder` `wheel_encoder_node` | bench only (no launch file starts it) | `port` | the node's default |

The rule matches vendor `1a86` with product `7523`, `7522` or `5523`. Those are
all the WCH ids the kernel's `ch341` driver binds, and the `-port0` in the
by-id name shows the board uses that driver. It matches the product as well as
the vendor because udev's `ATTRS{}` also matches parent devices: a
vendor-only rule would fire for anything plugged in behind a WCH USB hub chip,
the lidar included. The C1 (`10c4`) and the GPS never match.

**Only one CH340 device may be on the robot.** The CH340 has no USB serial
number, so a second one (another Arduino Nano clone, say) looks identical to
udev and the two would fight over `/dev/motor`.

Install: the same one-time `sudo deployment/udev/install_udev.sh` as the lidar
installs both rules (and the RealSense one), re-triggers the plugged-in
devices, and prints `OK: ... /dev/motor -> ttyUSBn` (or says the board is not
plugged in). It exits with an error if `/dev/motor` and `/dev/rplidar` ever
point at the same tty.

When `/dev/motor` is missing:

- `startup.sh` logs it in its "serial devices" stage (`latest-startup.log`).
  It names what to run if the rule is not installed or differs from the
  repo's copy, and otherwise asks whether the board is plugged in. It cannot
  sudo, so it only warns.
- `joystick_node` and `arduino_bridge` log an ERROR every 10 s (for example
  "`/dev/motor does not exist because its udev rule is not installed ... Run
  sudo deployment/udev/install_udev.sh`") and retry the port every second.
  They never fall back to a `/dev/ttyUSB*`. Teleop recovers by itself when the
  board appears or is re-plugged, without a restart.

### Pi verification (TDM-18)

Not done yet: the Pi was unplugged when this landed. With the robot powered
and this code on the Pi:

1. `cd ~/delivery-robo && sudo deployment/udev/install_udev.sh`. Expect
   `OK: ... /dev/rplidar -> ttyUSBn` and `OK: ... /dev/motor -> ttyUSBm`.
2. Record the board's product id (it was never captured):
   `udevadm info -q property -n /dev/motor | grep -E 'ID_VENDOR_ID|ID_MODEL_ID'`
   should print `ID_VENDOR_ID=1a86` and `ID_MODEL_ID=7523` (or `7522`/`5523`).
   If `/dev/motor` did not appear, run the same command on the board's
   `/dev/ttyUSBn`. Add any other id to `99-motor.rules` and to
   `my_bringup/test/test_serial_ports.py`.
3. Plug order A: unplug both boards, plug in the motor board, then the C1.
   `ls -l /dev/motor /dev/rplidar` must show two different `ttyUSB`s.
4. Plug order B: unplug both, plug in the C1 first, then the motor board.
   The `ttyUSB` numbers swap. The links must still point at different ttys.
5. `sudo reboot` with both plugged in. After boot, the same check holds, and
   the "serial devices" stage of `~/.local/state/delivery-robo/latest-startup.log`
   shows both links with no WARNING.
6. In `mode: teleop` (after each of 3-5): the stick drives and steers the
   motors, and at the same time `ros2 topic hz /scan` shows ~10 Hz. The logs
   (`~/.ros/log/`) have no "multiple access on port" and no sllidar timeouts.
7. With teleop running, unplug the motor board. `control_node` logs
   `Error writing to serial ...; reopening`, then `/dev/motor does not exist:
   is the motor-controller board plugged in?`. Plug it back in: it logs
   `Opened serial port: /dev/motor` and the stick drives again, no restart.
8. Optional, `mode: autonomy`: `arduino_bridge` logs `opened /dev/motor` and
   `Arduino ready`, and `/scan` stays at ~10 Hz.

## RealSense depth camera

An Intel RealSense D4xx on a **USB 3** port. The driver is Intel's
`realsense2_camera` from apt. `master_launch.py` starts it in both modes,
with `my_bringup/depth_obstacles` next to it. `realsense:=false` turns both
off. Params are in `ros2_ws/src/my_bringup/config/realsense.yaml`.

One-time setup (Pi or laptop):

```sh
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-librealsense2
sudo deployment/udev/install_udev.sh   # also installs 99-realsense-libusb.rules
```

The apt package ships no udev rules. Without `99-realsense-libusb.rules`
(Intel's, vendored from librealsense v2.58.4), the driver can't open the
camera as a normal user.

Topics (namespace '' + node name `camera`, so no `/camera/camera/...`):

- `/camera/color/image_raw`, `/camera/depth/image_rect_raw`,
  `/camera/aligned_depth_to_color/image_raw` (+ `camera_info`), 640x480@15
- `/camera/obstacles`: `PointCloud2` in `camera_depth_optical_frame`. These are
  the depth points 0.05-1.0 m above the ground, so floor and overhangs are removed.
- `/camera/scan`: `LaserScan` in `base_link`, the same obstacles flattened.
  A finite range is a hit, `+inf` means floor seen and free, `NaN` means no data.
- TF `base_link -> camera_link` comes from the URDF (`camera_*` properties in
  `robot.urdf.xacro`). The driver adds `camera_link -> camera_*_optical_frame`.

Hot-plug is handled by the driver itself: it waits for a camera at startup and
reconnects after an unplug (`reconnect_timeout`).

## Lidar -> costmap

`ros2_ws/src/my_bringup/config/costmap_lidar.example.yaml` is an **example, not
launched** Nav2 (Jazzy) params snippet for when costmap work starts (here or in
delivery-autonomy's MPPI stack). It defines `local_costmap` (global frame
`odom`) and `global_costmap` (global frame `map`), each with an
`obstacle_layer` + `inflation_layer` fed by one observation source `scan`:
`/scan_filtered` (LaserScan, `sensor_frame: lidar_link`), marking + clearing,
`obstacle_max_range: 8.0`, `raytrace_max_range: 10.0`,
`robot_base_frame: base_link`. The footprint is the sim chassis (0.8 x 0.4 m)
until TDM-13 confirms the real one. No launch file loads it — copy the
sections into the real Nav2 params file when wiring it up.

What the robot publishes for Nav2 (both modes, from `master_launch.py`, while
the C1 is plugged in; `lidar:=false` turns it off):

- `/scan`: raw `sensor_msgs/LaserScan` from `sllidar_node`, ~10 Hz, frame `lidar_link`
- `/scan_filtered`: the same scan with the robot body removed (laser_filters)
- TF `base_link -> lidar_link` (and `base_link -> base_footprint`) from `robot_state_publisher`

To check that Nav2 really builds a costmap from it (robot-centred, no odometry
needed), run next to the robot stack and view `/costmap` in RViz as a
Map display with Fixed Frame `base_link`:

```bash
sudo apt install ros-jazzy-nav2-costmap-2d ros-jazzy-nav2-lifecycle-manager   # once
ros2 launch my_bringup costmap_check.launch.py            # or scan_topic:=/scan
ros2 launch my_bringup costmap_check.launch.py sources:=camera   # lidar | camera | both
```

`sources` defaults to `both`: the lidar's `/scan_filtered` plus the camera's
`/camera/scan`. The camera source marks obstacles below the lidar plane,
like a shoebox, and clears them again once they're gone. The example config
(`costmap_lidar.example.yaml`) has the same `camera` source.
