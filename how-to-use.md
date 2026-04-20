# VIO — How to Use

Visual-Inertial Odometry stack for Intel RealSense D435i + SBG IMU.
Indoor, no GPS required. Fuses RTAB-Map visual odometry with SBG IMU data
that comes from the **rossing** container over a shared ROS master.

---

## Architecture at a glance

```
rossing (existing container)        vio (this container)
────────────────────────────        ──────────────────────────────────
roscore                        ←──  ROS_MASTER_URI=localhost:11311
sbg_device node
  /imu/data          ──────────────►  robot_localization EKF
  /sbg/ekf_nav       ──────────────►  robot_localization EKF
  /sbg/imu_data      (available)

RealSense D435i (USB3)
  /camera/color/image_raw      ──►  rtabmap_ros
  /camera/aligned_depth_to_color ►  rtabmap_ros
                                       │
                                  /rtabmap/odom ──► EKF ──► /odometry/filtered
                                  /rtabmap/cloud_map
                                       │
                                     RViz + vio_trajectory.py
```

---

## Known issues and fixes

### rtabmap node not found
If you see `Cannot locate node of type [rtabmap]`, the apt package installed the
binary without execute permission. Fix — rebuild the image (the Dockerfile now
has `chmod +x` for all rtabmap binaries):
```powershell
docker compose build --no-cache
docker compose up -d
```

### RViz — "could not connect to display"
RViz needs X11 which requires extra setup on Windows. Two options:

**Option A — VcXsrv (recommended):**
1. Download and install VcXsrv from sourceforge
2. Launch XLaunch → Multiple windows → Display 0 → tick "Disable access control"
3. In PowerShell before starting the container:
   ```powershell
   $env:DISPLAY = "host.docker.internal:0.0"
   docker compose up -d
   ```
4. Inside the container, uncomment the RViz block in `vio_full.launch` and relaunch,
   OR run RViz manually:
   ```bash
   rviz -d /app/config/rviz_vio.rviz
   ```

**Option B — skip RViz, use trajectory PNG instead:**
RViz is commented out of the launch file by default.
Run `python3 /app/scripts/vio_trajectory.py` — it writes `/app/vio_trajectory.png`
every second which you can open in Windows Explorer while the system runs.

### No RealSense devices found
The D435i USB must be forwarded into the container via usbipd (see Step 1 below).

---

## Step-by-step startup

### 1 — Attach USB devices (Windows + WSL / usbipd)

```bash
# List attached USB devices
usbipd list

# Attach SBG IMU (find its busid from the list)
usbipd attach --wsl --busid <SBG-busid>

# Attach RealSense D435i
usbipd attach --wsl --busid <RealSense-busid>
```

### 2 — Start the rossing container (IMU source)

```bash
cd E:\#EditorCodes\WITHOUT_AI\rossing

docker compose up -d

# Shell into it
docker exec -it rossing bash

# Inside rossing: start roscore + SBG driver
roscore &
sleep 2
roslaunch /app/launch/sbg_imu.launch
```

Leave this terminal running.

### 3 — Build and start the VIO container

```bash
cd E:\#EditorCodes\VIO

# First time only — build the image (takes ~5 min, downloads ~2 GB)
docker compose build

# Start the container
docker compose up -d

# Open a shell
docker exec -it vio bash
```

### 4 — Verify SBG topics are visible

```bash
# Inside the vio container — these should appear if rossing is running
rostopic list | grep -E "imu|sbg"

# Expected output includes:
#   /imu/data
#   /sbg/imu_data
#   /sbg/ekf_euler
#   /sbg/ekf_nav
```

If nothing appears, check `ROS_MASTER_URI` is `http://localhost:11311` in both containers.

### 5 — Launch the full VIO pipeline

```bash
# Inside the vio container
roslaunch /app/launch/vio_full.launch
```

This starts in order:
1. **RealSense driver** — RGB + aligned depth at 30 Hz
2. **Static TF publishers** — declares camera↔base↔IMU frame relationships
3. **RTAB-Map** — visual odometry + loop closure detection
4. **robot_localization EKF** — fuses VO with SBG IMU
5. **RViz** — opens the pre-configured 3D visualization

### 6 — Run the trajectory logger (separate terminal)

```bash
docker exec -it vio bash
python3 /app/scripts/vio_trajectory.py
```

- Updates `/app/vio_trajectory.png` every second
- Publishes `/vio/path` for the RViz trajectory ribbon
- Press `Ctrl-C` for a session summary

---

## RViz panels explained

| Display | Topic | What it shows |
|---|---|---|
| RealSense Live Cloud | `/camera/depth/color/points` | Coloured live depth from D435i |
| RTAB-Map World Cloud | `/rtabmap/cloud_map` | Accumulated 3D map of the environment |
| VIO Trajectory | `/vio/path` | Green path ribbon (EKF fused pose) |
| Filtered Pose | `/odometry/filtered` | Red arrow — current fused position |
| RGB Camera Feed | `/camera/color/image_raw` | Live colour camera |
| TF Frames | — | Coordinate frame axes |

---

## Useful diagnostic commands (inside vio container)

```bash
# Check all active topics
rostopic list

# Verify visual odometry is running (should be ~30 Hz)
rostopic hz /rtabmap/odom

# Verify EKF output is running
rostopic hz /odometry/filtered

# Live fused pose
rostopic echo /odometry/filtered

# Check RTAB-Map status
rostopic echo /rtabmap/info

# View TF tree as a graph (saves to /tmp/frames.pdf)
rosrun tf2_tools view_frames.py
```

---

## Tuning

### If tracking is lost frequently (feature-poor walls, dark corridors)

Edit [app/config/rtabmap.yaml](app/config/rtabmap.yaml):
```yaml
Vis/MaxFeatures: "800"       # increase from 600
Vis/MinInliers:  "8"         # lower the acceptance threshold
Kp/MaxDepth:     "5.0"       # allow deeper feature points
```

### If the map drifts in a large room

Loop closure will correct it when you revisit the same area.
If you never revisit, increase keyframe memory:
```yaml
Mem/STMSize: "60"
```

### If EKF output is jittery

Edit [app/config/ekf_fusion.yaml](app/config/ekf_fusion.yaml) and lower the
process noise diagonal values (trusts the model more, smooths out sensor noise).

### Camera-IMU offset correction

If the SBG IMU is physically offset from the RealSense, edit the static TF
arguments in [app/launch/vio_full.launch](app/launch/vio_full.launch):

```xml
<!-- args="x y z  roll pitch yaw  parent child" (metres, radians) -->
<node ... args="0.05 0 -0.02  0 0 0  base_link imu_link_ned"/>
```

---

## Fresh start (clear map database)

```bash
rm /app/rtabmap.db
```

RTAB-Map will rebuild the map from scratch on next launch.

---

## File structure

```
VIO/
├── Dockerfile                        ROS Noetic + RealSense + RTAB-Map
├── docker-compose.yml                container config (network_mode: host)
└── app/
    ├── launch/
    │   ├── vio_full.launch           master launch (run this)
    │   ├── realsense.launch          RealSense D435i driver
    │   ├── rtabmap.launch            RTAB-Map visual odometry + SLAM
    │   └── ekf_fusion.launch         robot_localization EKF node
    ├── config/
    │   ├── rtabmap.yaml              RTAB-Map indoor tuning params
    │   ├── ekf_fusion.yaml           EKF sensor fusion config
    │   └── rviz_vio.rviz             pre-configured RViz layout
    ├── scripts/
    │   └── vio_trajectory.py         trajectory logger + PNG plotter
    ├── rtabmap.db                    (created at runtime — RTAB-Map map)
    └── vio_trajectory.png            (created at runtime — live plot)
```
