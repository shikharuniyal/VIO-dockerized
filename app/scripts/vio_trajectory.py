#!/usr/bin/env python3
"""
VIO Trajectory + Map Node
--------------------------
Subscribes to:
  /rtabmap/odom       — SLAM loop-closure corrected odometry (nav_msgs/Odometry)
  /rtabmap/grid_map   — live 2-D occupancy grid built by RTAB-Map (nav_msgs/OccupancyGrid)
  /rtabmap/info       — loop-closure events (rtabmap_msgs/Info)
  /camera/imu_filtered — Madgwick-filtered D435i IMU (for accel panel)

Outputs:
  /vio/path                → nav_msgs/Path for RViz
  /app/vio_trajectory.png  → 6-panel figure, updated every second
  /app/vio_map.png         → occupancy grid with trajectory overlay, updated every 2 s

Usage:
  python3 vio_trajectory.py             # default: D435i IMU accel panel
  python3 vio_trajectory.py --imu sbg  # SBG accel panel instead
"""

import argparse
import math
from collections import deque

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
from mpl_toolkits.mplot3d import Axes3D   # noqa: F401
import numpy as np

import rospy
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu

try:
    from rtabmap_msgs.msg import Info as RtabmapInfo
    HAS_RTABMAP_MSGS = True
except ImportError:
    try:
        from rtabmap_ros.msg import Info as RtabmapInfo
        HAS_RTABMAP_MSGS = True
    except ImportError:
        HAS_RTABMAP_MSGS = False


# ── State ──────────────────────────────────────────────────────────────────────

MAX_POINTS = 2000

position   = np.zeros(3)
velocity   = np.zeros(3)
euler      = np.zeros(3)
imu_accel  = np.zeros(3)

position_history = deque(maxlen=MAX_POINTS)
velocity_history = deque(maxlen=MAX_POINTS)
euler_history    = deque(maxlen=MAX_POINTS)
accel_history    = deque(maxlen=MAX_POINTS)
time_history     = deque(maxlen=MAX_POINTS)

loop_closures    = 0
last_lc_time     = 0.0

grid_map         = None   # latest OccupancyGrid message
grid_lock        = False  # simple flag to avoid partial updates

start_time  = None
path_msg    = Path()
path_pub    = None
last_traj_t = 0.0
last_map_t  = 0.0


# ── Helpers ────────────────────────────────────────────────────────────────────

def quat_to_euler(x, y, z, w):
    roll  = math.degrees(math.atan2(2.0*(w*x + y*z), 1.0 - 2.0*(x*x + y*y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0*(w*y - z*x)))))
    yaw   = math.degrees(math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z)))
    return np.array([roll, pitch, yaw])


# ── ROS Callbacks ──────────────────────────────────────────────────────────────

def odom_callback(msg):
    global position, velocity, euler, start_time, last_traj_t, last_map_t

    now = rospy.get_time()
    if start_time is None:
        start_time = now
        rospy.loginfo("VIO Trajectory: recording started")

    elapsed = now - start_time

    p = msg.pose.pose.position
    position = np.array([p.x, p.y, p.z])

    q = msg.pose.pose.orientation
    euler = quat_to_euler(q.x, q.y, q.z, q.w)

    t = msg.twist.twist.linear
    velocity = np.array([t.x, t.y, t.z])

    position_history.append(position.copy())
    velocity_history.append(velocity.copy())
    euler_history.append(euler.copy())
    accel_history.append(imu_accel.copy())
    time_history.append(elapsed)

    ps = PoseStamped()
    ps.header = msg.header
    ps.pose   = msg.pose.pose
    path_msg.header = msg.header
    path_msg.poses.append(ps)
    if path_pub is not None:
        path_pub.publish(path_msg)

    if len(time_history) % 30 == 0:
        spd = np.linalg.norm(velocity)
        rospy.loginfo(
            f"[{elapsed:.1f}s] "
            f"Pos: x={position[0]:.3f} y={position[1]:.3f} z={position[2]:.3f} m  "
            f"Speed: {spd:.3f} m/s  Yaw: {euler[2]:.1f}°  "
            f"Loop closures: {loop_closures}"
        )

    if now - last_traj_t >= 1.0 and len(time_history) >= 2:
        last_traj_t = now
        save_trajectory_plot()

    if now - last_map_t >= 2.0 and grid_map is not None:
        last_map_t = now
        save_map_plot()


def imu_callback(msg):
    global imu_accel
    a = msg.linear_acceleration
    imu_accel = np.array([a.x, a.y, a.z])


def grid_map_callback(msg):
    global grid_map
    grid_map = msg


def rtabmap_info_callback(msg):
    global loop_closures, last_lc_time
    if msg.loopClosureId > 0:
        loop_closures += 1
        last_lc_time = rospy.get_time()
        rospy.loginfo(f"Loop closure #{loop_closures} detected! (node {msg.loopClosureId})")


# ── Trajectory plot (6 panels) ─────────────────────────────────────────────────

def save_trajectory_plot():
    if len(position_history) < 2:
        return

    pos   = np.array(position_history)
    vel   = np.array(velocity_history)
    eul   = np.array(euler_history)
    acc   = np.array(accel_history)
    times = np.array(time_history)

    diffs     = np.diff(pos, axis=0)
    distances = np.cumsum(np.linalg.norm(diffs, axis=1))
    distances = np.insert(distances, 0, 0.0)
    speed     = np.linalg.norm(vel, axis=1)

    fig = plt.figure(figsize=(18, 10))
    fig.patch.set_facecolor('#1a1a2e')
    ax_col = '#e0e0e0'
    grid_col = '#2a2a4a'

    def style(ax, title, xlabel='', ylabel=''):
        ax.set_facecolor('#16213e')
        ax.set_title(title, color=ax_col, fontsize=9, fontweight='bold', pad=6)
        ax.tick_params(colors='#aaaaaa', labelsize=7)
        for spine in ax.spines.values():
            spine.set_edgecolor('#444466')
        if xlabel:
            ax.set_xlabel(xlabel, color='#aaaaaa', fontsize=7)
        if ylabel:
            ax.set_ylabel(ylabel, color='#aaaaaa', fontsize=7)
        ax.grid(color=grid_col, linewidth=0.4, linestyle='--', alpha=0.7)

    # colour the trajectory path by time (hot colormap — cold=start, hot=recent)
    path_colors = plt.cm.plasma(np.linspace(0.2, 1.0, max(len(pos)-1, 1)))

    # ── Panel 1: 3-D trajectory ──
    ax1 = fig.add_subplot(2, 3, 1, projection='3d')
    ax1.set_facecolor('#16213e')
    for i in range(len(pos)-1):
        ax1.plot(pos[i:i+2, 0], pos[i:i+2, 1], pos[i:i+2, 2],
                 color=path_colors[i], linewidth=1.0)
    ax1.scatter([pos[0, 0]],  [pos[0, 1]],  [pos[0, 2]],
                color='#00ff88', s=60, label='start', zorder=5, edgecolors='white', linewidths=0.5)
    ax1.scatter([pos[-1, 0]], [pos[-1, 1]], [pos[-1, 2]],
                color='#ff4444', s=60, label='now',   zorder=5, edgecolors='white', linewidths=0.5)
    ax1.set_xlabel('X (m)', color='#aaaaaa', fontsize=6)
    ax1.set_ylabel('Y (m)', color='#aaaaaa', fontsize=6)
    ax1.set_zlabel('Z (m)', color='#aaaaaa', fontsize=6)
    ax1.set_title('3-D Trajectory', color=ax_col, fontsize=9, fontweight='bold')
    ax1.tick_params(colors='#aaaaaa', labelsize=5)
    ax1.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc')
    ax1.set_facecolor('#16213e')

    # ── Panel 2: Top-down map with loop closure markers ──
    ax2 = fig.add_subplot(2, 3, 2)
    for i in range(len(pos)-1):
        ax2.plot(pos[i:i+2, 0], pos[i:i+2, 1], color=path_colors[i], linewidth=1.0)
    ax2.scatter([pos[0, 0]],  [pos[0, 1]],  color='#00ff88', s=60, zorder=5,
                label='start', edgecolors='white', linewidths=0.5)
    ax2.scatter([pos[-1, 0]], [pos[-1, 1]], color='#ff4444', s=60, zorder=5,
                label=f'now  (LC: {loop_closures})', edgecolors='white', linewidths=0.5)
    ax2.set_aspect('equal', adjustable='box')
    ax2.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc')
    style(ax2, 'Top-Down Path (XY)', 'X (m)', 'Y (m)')

    # ── Panel 3: Height + IMU Z-accel ──
    ax3 = fig.add_subplot(2, 3, 3)
    ax3.plot(times, pos[:, 2], color='#ffaa00', linewidth=1.0, label='Z height')
    ax3_r = ax3.twinx()
    ax3_r.plot(times, acc[:, 2], color='#ff6688', linewidth=0.6, alpha=0.6, label='az (m/s²)')
    ax3_r.tick_params(colors='#aaaaaa', labelsize=6)
    ax3_r.yaxis.label.set_color('#aaaaaa')
    ax3.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc', loc='upper left')
    ax3_r.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc', loc='upper right')
    style(ax3, 'Height + Z-Accel', 'Time (s)', 'Z (m)')

    # ── Panel 4: Velocity ──
    ax4 = fig.add_subplot(2, 3, 4)
    ax4.fill_between(times, speed, alpha=0.15, color='#ffffff')
    ax4.plot(times, vel[:, 0], color='#ff5555', linewidth=0.8, label='vx')
    ax4.plot(times, vel[:, 1], color='#55ff55', linewidth=0.8, label='vy')
    ax4.plot(times, vel[:, 2], color='#5599ff', linewidth=0.8, label='vz')
    ax4.plot(times, speed,     color='#ffffff',  linewidth=1.2, linestyle='--', label='|v|')
    ax4.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc')
    style(ax4, 'Velocity vs Time', 'Time (s)', 'm/s')

    # ── Panel 5: Euler angles ──
    ax5 = fig.add_subplot(2, 3, 5)
    ax5.plot(times, eul[:, 0], color='#ff5555', linewidth=0.8, label='Roll')
    ax5.plot(times, eul[:, 1], color='#55ff55', linewidth=0.8, label='Pitch')
    ax5.plot(times, eul[:, 2], color='#5599ff', linewidth=1.0, label='Yaw')
    ax5.axhline(0, color='#555577', linewidth=0.4, linestyle=':')
    ax5.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc')
    style(ax5, 'Orientation (IMU tight-coupled)', 'Time (s)', 'Degrees')

    # ── Panel 6: Distance + speed band ──
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.fill_between(times, distances, alpha=0.2, color='#cc44ff')
    ax6.plot(times, distances, color='#cc44ff', linewidth=1.0, label='distance')
    ax6_r = ax6.twinx()
    ax6_r.plot(times, speed, color='#44ccff', linewidth=0.7, alpha=0.7, label='speed')
    ax6_r.tick_params(colors='#aaaaaa', labelsize=6)
    ax6.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc', loc='upper left')
    ax6_r.legend(fontsize=6, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc', loc='lower right')
    style(ax6, 'Cumulative Distance', 'Time (s)', 'Distance (m)')

    total_dist = distances[-1]
    elapsed    = times[-1]
    fig.suptitle(
        f"VIO  ·  Runtime: {elapsed:.1f}s  ·  Distance: {total_dist:.2f}m  ·  "
        f"Max-H: {pos[:, 2].max():.2f}m  ·  Speed: {speed[-1]:.3f}m/s  ·  "
        f"Loop closures: {loop_closures}",
        color=ax_col, fontsize=10, fontweight='bold'
    )
    plt.tight_layout(rect=[0, 0, 1, 0.95])
    plt.savefig('/app/vio_trajectory.png', dpi=110, facecolor=fig.get_facecolor(), bbox_inches='tight')
    plt.close(fig)


# ── Map plot ───────────────────────────────────────────────────────────────────

def save_map_plot():
    """Render the RTAB-Map 2-D occupancy grid with the trajectory overlaid."""
    if grid_map is None or len(position_history) < 2:
        return

    w    = grid_map.info.width
    h    = grid_map.info.height
    res  = grid_map.info.resolution          # metres/cell
    ox   = grid_map.info.origin.position.x  # world coord of cell (0,0)
    oy   = grid_map.info.origin.position.y

    # OccupancyGrid data: -1=unknown, 0=free, 100=occupied
    data = np.array(grid_map.data, dtype=np.int16).reshape((h, w))

    # Map to display image: unknown=dark grey, free=light, occupied=dark
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[data == -1]  = [40,  40,  50]   # unknown — near-black
    img[data == 0]   = [220, 225, 235]  # free    — light grey-blue
    img[data > 50]   = [30,  30,  40]   # occupied — dark

    # Convert trajectory positions → pixel coords
    pos = np.array(position_history)
    px  = ((pos[:, 0] - ox) / res).astype(int)
    py  = ((pos[:, 1] - oy) / res).astype(int)
    # clip to image bounds
    valid = (px >= 0) & (px < w) & (py >= 0) & (py < h)
    px, py = px[valid], py[valid]

    # Draw trajectory as coloured pixels (plasma colormap)
    n = len(px)
    if n > 1:
        cmap = plt.cm.plasma
        for i in range(n):
            c = cmap(i / n)
            r, g, b = int(c[0]*255), int(c[1]*255), int(c[2]*255)
            # draw a 2-px dot
            for dx in range(-1, 2):
                for dy in range(-1, 2):
                    xi, yi = px[i]+dx, py[i]+dy
                    if 0 <= xi < w and 0 <= yi < h:
                        img[yi, xi] = [r, g, b]

    fig, ax = plt.subplots(figsize=(10, 10))
    fig.patch.set_facecolor('#1a1a2e')
    ax.set_facecolor('#1a1a2e')

    # OccupancyGrid row 0 = bottom of map → flip vertically for display
    ax.imshow(np.flipud(img), origin='upper',
              extent=[ox, ox + w*res, oy, oy + h*res])

    # Overlay trajectory line
    world_x = pos[valid, 0]
    world_y = pos[valid, 1]
    if len(world_x) > 1:
        ax.scatter(world_x[0],  world_y[0],  color='#00ff88', s=80, zorder=5,
                   label='start', edgecolors='white', linewidths=0.8)
        ax.scatter(world_x[-1], world_y[-1], color='#ff4444', s=80, zorder=5,
                   label='now',   edgecolors='white', linewidths=0.8)

    elapsed = time_history[-1] if time_history else 0.0
    diffs   = np.diff(np.array(position_history), axis=0)
    dist    = np.sum(np.linalg.norm(diffs, axis=1))

    ax.set_title(
        f"RTAB-Map 2-D Occupancy Grid  ·  {res*100:.0f} cm/cell\n"
        f"Runtime: {elapsed:.1f}s  ·  Distance: {dist:.2f}m  ·  Loop closures: {loop_closures}",
        color='#e0e0e0', fontsize=10, fontweight='bold'
    )
    ax.set_xlabel('X (m)', color='#aaaaaa', fontsize=8)
    ax.set_ylabel('Y (m)', color='#aaaaaa', fontsize=8)
    ax.tick_params(colors='#aaaaaa', labelsize=7)
    for spine in ax.spines.values():
        spine.set_edgecolor('#444466')
    ax.legend(fontsize=8, facecolor='#16213e', edgecolor='#444466', labelcolor='#cccccc')

    # Colour bar showing trajectory time progression
    sm = plt.cm.ScalarMappable(cmap='plasma', norm=mcolors.Normalize(vmin=0, vmax=elapsed))
    sm.set_array([])
    cbar = plt.colorbar(sm, ax=ax, fraction=0.03, pad=0.02)
    cbar.set_label('Time (s)', color='#aaaaaa', fontsize=7)
    cbar.ax.tick_params(colors='#aaaaaa', labelsize=6)

    plt.tight_layout()
    plt.savefig('/app/vio_map.png', dpi=120, facecolor=fig.get_facecolor(), bbox_inches='tight')
    plt.close(fig)
    rospy.logdebug("Map saved → /app/vio_map.png")


# ── Main ───────────────────────────────────────────────────────────────────────

IMU_TOPICS = {
    'sbg':       '/imu/data',
    'realsense': '/camera/imu_filtered',
}


def main():
    global path_pub

    parser = argparse.ArgumentParser(description='VIO Trajectory + Map Logger')
    parser.add_argument(
        '--imu', choices=['sbg', 'realsense'], default='realsense',
        help="IMU for the accel display panel. Default: realsense"
    )
    args, _ = parser.parse_known_args()
    imu_topic = IMU_TOPICS[args.imu]

    rospy.init_node('vio_trajectory', anonymous=False)
    rospy.loginfo("VIO Trajectory + Map node started")
    rospy.loginfo(f"  Odometry    : /rtabmap/odom  (SLAM corrected)")
    rospy.loginfo(f"  Grid map    : /rtabmap/grid_map")
    rospy.loginfo(f"  IMU panel   : {imu_topic}")
    rospy.loginfo(f"  Trajectory  : /app/vio_trajectory.png  (1 s)")
    rospy.loginfo(f"  Map         : /app/vio_map.png          (2 s)")

    path_pub = rospy.Publisher('/vio/path', Path, queue_size=5, latch=True)

    rospy.Subscriber('/rtabmap/odom',      Odometry,       odom_callback,     queue_size=10)
    rospy.Subscriber('/rtabmap/grid_map',  OccupancyGrid,  grid_map_callback, queue_size=1)
    rospy.Subscriber(imu_topic,            Imu,            imu_callback,      queue_size=10)

    if HAS_RTABMAP_MSGS:
        rospy.Subscriber('/rtabmap/info', RtabmapInfo, rtabmap_info_callback, queue_size=10)
        rospy.loginfo("  Loop closure events: subscribed (/rtabmap/info)")
    else:
        rospy.logwarn("  rtabmap_msgs not found — loop closure counter disabled")

    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if len(position_history) > 1:
            pos        = np.array(position_history)
            diffs      = np.diff(pos, axis=0)
            total_dist = np.sum(np.linalg.norm(diffs, axis=1))
            elapsed    = time_history[-1] if time_history else 0.0

            rospy.loginfo("─── VIO Session Summary ─────────────────────────")
            rospy.loginfo(f"  Run time       : {elapsed:.1f} s")
            rospy.loginfo(f"  Total distance : {total_dist:.3f} m")
            rospy.loginfo(f"  Max height     : {pos[:, 2].max():.3f} m")
            rospy.loginfo(f"  Loop closures  : {loop_closures}")
            rospy.loginfo(f"  Final position : x={pos[-1,0]:.3f} y={pos[-1,1]:.3f} z={pos[-1,2]:.3f} m")
            rospy.loginfo("─────────────────────────────────────────────────")
            save_trajectory_plot()
            save_map_plot()
            rospy.loginfo("Trajectory → /app/vio_trajectory.png")
            rospy.loginfo("Map        → /app/vio_map.png")


if __name__ == '__main__':
    main()
