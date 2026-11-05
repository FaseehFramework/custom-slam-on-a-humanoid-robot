# AgiBot X2 Ultra — Custom SLAM

Goal: run **our own SLAM algorithm** on an AgiBot X2 Ultra, consuming the robot's
LiDAR + IMU and publishing pose estimates back into the slot the vendor stack
already expects.

This document is the result of a read-only reconnaissance of a live robot. It is
split into **What we know** (the system as it actually is) and **What we learnt**
(the traps we fell into getting there — read this one, it will save you hours).

Status: **Point-LIO running on real X2 Ultra data.** ~0.097 m drift over 120 s of walking
(~0.5 %), 1 mm vertical drift. Recon complete, walking dataset captured and verified. No
vendor files modified, nothing started or stopped on the robot.

---

## Quick start

```bash
ssh-keygen -t ed25519 -N '' -f ~/.ssh/id_ed25519     # if you have no key
ssh-copy-id -i ~/.ssh/id_ed25519.pub run@192.168.4.31  # soc1 first
# then, with ~/.ssh/config below in place:
ssh-copy-id -i ~/.ssh/id_ed25519.pub soc0
ssh-copy-id -i ~/.ssh/id_ed25519.pub soc2
```

`~/.ssh/config`:

```
Host soc1
    HostName 192.168.4.31
    User run
    IdentityFile ~/.ssh/id_ed25519

Host soc0
    HostName 10.0.1.40
    User run
    IdentityFile ~/.ssh/id_ed25519
    ProxyJump soc1

Host soc2
    HostName 10.0.1.42
    User run
    IdentityFile ~/.ssh/id_ed25519
    ProxyJump soc1
```

Then, **on soc1**, to see the real ROS 2 graph:

```bash
source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/agibot/software/entry/cfg/ros_dds_configuration.xml

ros2 topic list --no-daemon                                     # NOTE: --no-daemon
ros2 topic echo --no-daemon --qos-reliability best_effort --once \
  /aima/hal/sensor/lidar_chest_front/lidar_pointcloud            # NOTE: best_effort
```

Both flags are mandatory. Omitting either makes the robot look broken. See
[Lesson 1](#lesson-1-the-ros-2-daemon-was-lying-to-us) and
[Lesson 2](#lesson-2-qos-best_effort-vs-reliable).

---

# What we know

## Compute topology

Three panels, all `aarch64`, all with hostname `agi`, all logged in as user `run`.

| Panel | Role | develop0 | Other interfaces |
|---|---|---|---|
| **soc0** | Motion control | `10.0.1.40` | `ethercat0` (UP), `can0`/`can1` (DOWN), `hotspot0` `192.168.88.88` |
| **soc1** | **Perception** — Jetson Orin | `10.0.1.41` | `wifi0` `192.168.4.31`, `sensor0` `10.11.1.1/24`, `can0` (DOWN) |
| **soc2** | Audio / interaction | `10.0.1.42` | — |

- **soc1 is the only way in.** It is dual-homed: your WiFi on `wifi0`, the robot's
  internal panel LAN on `develop0`. soc0 and soc2 live on `10.0.1.0/24` and are not
  routable from your laptop — every connection to them hops through soc1.
- Each panel also has `ssh0@develop0` on `10.0.200.4x/24`, a VLAN child of develop0
  that appears to be a management network.
- **`sensor0` (`10.11.1.1/24`) is a dedicated sensor subnet** with soc1 as `.1`.
  The LiDAR is the only device on it, at `.100`.

soc1 is **JetPack 6.2** (L4T `R36.4.3`, Ubuntu 22.04 base) with **ROS 2 Humble** at
`/opt/ros/humble`. soc0 and soc2 are Ubuntu 22.04.5.

## Robot identity

From `/agibot/software/param/info/`:

```
sku              = X2 Ultra
series           = x2
hardware_version = t2d5
form             = with_casing
project_id       = lx2501_3
omp_server       = emqx.agibot.com     # vendor MQTT broker — a phone-home path
```

## Sensors

### LiDAR — RoboSense E1R

| | |
|---|---|
| Address | `10.11.1.100` on `sensor0` (MAC `08:48:57:0a:d7:ea`) |
| MSOP (point data) | UDP **6699**, 1200-byte payloads, magic `55 aa 5a a5` |
| DIFOP (device info) | UDP **7788**, 256-byte payloads |
| Firmware | `3.0.2` |
| Serial | `3031BEDF37DE` |
| TCP ports | **none open** — pure UDP streaming device, no web UI |

The port pair 6699/7788 is RoboSense-specific (Velodyne/Hesai use 2368/8308, Ouster
7502/7503, Livox the 56000s), which is how the vendor was identified before any
config file confirmed it.

Link health on `sensor0`: MTU 1500 (device max 9194), and over one session
**9.2 GB / 7.9M packets with 0 errors and 0 drops**. The existing pipeline is not
losing data and does not need jumbo frames — payloads are 1200 bytes, so nothing
fragments.

### IMUs — there are four

| Topic | Rate | Source | Notes |
|---|---|---|---|
| `/aima/hal/sensor/lidar_chest_front/imu` | **200 Hz** | E1R built-in | **what the SLAM uses** |
| `/aima/hal/imu/torso/state` | ~501 Hz | `soc0_hal_imu` | body IMU |
| `/aima/hal/imu/chest/state` | ~515 Hz | `soc0_hal_imu` | body IMU |
| `/aima/hal/sensor/stereo_head_front/imu` | 200 Hz | stereo head | |

The vendor SLAM uses **only the LiDAR's built-in IMU**, not the body IMUs. That is
the right call for tightly-coupled LIO — the IMU is rigidly co-located with the
LiDAR, so the extrinsic is tiny and stable. The 500 Hz body IMUs are available to
you as *additional* signal, not as a replacement.

Characterised from a live sample while stationary:

```
frame_id: lidar_imu_chest_front
orientation: (0,0,0,w=1), covariance all zeros   → 6-axis, NO orientation fusion
angular_velocity:    (0.0112, -0.0029, 0.0003) rad/s
linear_acceleration: (9.159, -0.213, 3.603) m/s²    ‖a‖ = 9.845 ≈ g
```

Two things that matter when configuring a LIO frontend:
- **Units are m/s², not g.** Several LIO configs have a flag for this; getting it
  wrong fails silently and looks like divergence.
- **6-axis, no orientation.** Your filter estimates attitude itself.
- Gravity splits between x and z (tilt ≈ 21.5°) — the chest LiDAR is angled downward.

### Walking dynamics (measured, 2026-10-06)

Measured from the LiDAR IMU over a ~2 minute walk, against our static baseline.
**This is the single most important measurement for algorithm selection.**

| | **Walking** | **Static** |
|---|---|---|
| `\|accel\|` mean | 9.933 m/s² | 9.840 m/s² |
| `\|accel\|` **sd** | **2.424** | **0.004** |
| `\|accel\|` min / max | **2.581 / 29.597** | 9.825 / 9.854 |
| `\|gyro\|` max | **3.080 rad/s** (176 °/s) | 0.014 |
| Δ`\|accel\|` per sample, max | **9.542 m/s²** | 0.010 |
| samples >5 m/s² off gravity | **5.37 %** | 0.00 % |

Interpretation:

- **Variance rises ~600×.** The static IMU is near-noiseless (sd 0.004 m/s²), so
  essentially all of the walking variance is real motion, not sensor noise.
- **The range spans 0.26 g to 3.02 g.** The 2.58 m/s² minimum is the chest going
  near-ballistic between footfalls; the 29.6 m/s² peaks are the impacts.
- **Mean gravity is preserved** (9.93 vs 9.84) ⇒ the accelerometer is **not
  saturating**, so the data is trustworthy rather than clipped.
- 200 Hz IMU / 10 Hz LiDAR = **20 IMU samples per scan**, with up to 9.5 m/s² change
  between consecutive samples. Intra-scan motion is large, so **deskewing is
  mandatory**, not an optimisation.

**Caution:** peaks at 3.02 g are sampled cleanly now, but if the E1R accelerometer is
configured at ±4 g, a faster gait or a stumble would clip. Confirm the configured
range before trusting data from more dynamic runs.

Reproduce with `/home/run/slam_ws/imu_walk.py`.

### Cameras

| Topic namespace | What |
|---|---|
| `/aima/hal/sensor/rgbd_head_front/` | Orbbec Gemini 330 — depth, rgb, imu, camera_infos |
| `/camera/` | the same Orbbec in its native namespace |
| `/aima/hal/sensor/stereo_head_front_left` / `_right` | stereo pair, 2064×1552 |
| `/aima/hal/sensor/rgb_head_front_center` | mono |
| `/aima/hal/sensor/rgb_head_rear` | mono |

Cameras are **hardware frame-synced via PWM at 40 Hz** (`camera_external_trigger_40hz`,
`pwm_out_camera_frame_sync.sh` in the HAL's `em_run.sh`). Good news for any later
visual-inertial work.

Also present: `/aima/hal/sensor/gnss`, `/aima/hal/sensor/touch_head`,
`/aima/hal/sensor/lidar_chest_front/lidar_status` (use this for health rather than
reinventing it).

## Time synchronisation — already solved

This is usually the hardest thing to get right on a multi-computer robot, and here
it is done for you. From the process list on soc1:

```
ptp4l -i sensor0  -f .../cfg/master0_time_sync.conf -H     # soc1 is MASTER to the LiDAR
ptp4l -i develop0 -f .../cfg/slave1_time_sync.conf  -H     # soc1 is SLAVE on the panel LAN
sys_time_sync_to_phc.sh sensor0                            # system clock -> sensor0 PHC
phc_time_sync_to_sys.sh develop0:1                         # develop0 PHC -> system clock
```

So there is a single PTP chain: **something upstream on the panel LAN (almost
certainly soc0) → soc1 → the LiDAR.** All three panels and the LiDAR share one
timebase. Confirmed on the wire — PTPv2 announce/sync/follow_up on `sensor0` with
grandmaster clock identity `0xa82bddfffed77012`, which is soc1's own `sensor0` MAC
(`a8:2b:dd:d7:70:12`).

Caveat worth knowing: that master advertises `clock class 248`, `time source 0xa0`
(internal oscillator) — it is free-running, not traceable to GPS. Fine for SLAM,
which needs *relative* consistency, not absolute truth.

The HAL is configured `use_lidar_clock: false`, i.e. points are stamped with the
PTP-disciplined system clock rather than the LiDAR's internal clock.

## Software stack

Vendor software lives in **`/agibot/software/`**. There is also an SDK source tree
at **`/home/agi/aimdk/src/`**.

The middleware is **AimRT** (AgiBot's own framework), bridged to ROS 2. Topics
suffixed `pb_3Aaimdk_2Eprotocol_2E...` are AimRT URL-encoding protobuf type names
(`pb:aimdk.protocol.X`) — those carry protobuf and need vendor `.proto` files.
**The topics we care about (LiDAR, IMU, odometry, TF) are native ROS 2 types**, so
the protobuf layer can be ignored entirely.

Processes are supervised by `em-server` (HTTP API on `0.0.0.0:50080`), driven by
`/agibot/software/entry/cfg/run_agibot.yaml`.

### Making `aimdk_msgs` types usable

By default `AMENT_PREFIX_PATH` is only `/opt/ros/humble`, so **no vendor message
type resolves** and any tool touching them fails. A prebuilt ament tree fixes it:

```bash
AIMDK=/home/agi/aimdk/src/aimdk_msgs/prebuilt_aarch64
export AMENT_PREFIX_PATH="$AIMDK:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$AIMDK/lib:$LD_LIBRARY_PATH"
```

**It is only a partial tree — 57 `.idl` files, not the full message set.**
Verified behaviour:

| Type | `ros2 interface show` | `.idl` present | Recordable |
|---|---|---|---|
| `aimdk_msgs/msg/JointStateArray` | OK | yes | **yes** |
| `aimdk_msgs/msg/McLocomotionVelocity` | OK | yes | **yes** |
| `aimdk_msgs/msg/ModuleInfo` | FAIL | no | **no** |
| `aimdk_msgs/msg/McBodyPose` | FAIL | no | **no** |

`ros2 interface show <type>` predicts recordability exactly, and is the cheap
preflight check — it runs locally with no DDS discovery.

### The nav/no_nav profile switch

There are three manifests in `entry/cfg/`:

```
802c00a8cc402381a4e2ad3c2a069129  run_agibot.yaml          <- active
c4ccba5081ef78a8899d1a6a54d3a113  run_agibot.yaml.nav
802c00a8cc402381a4e2ad3c2a069129  run_agibot.yaml.no_nav   <- identical to active
```

The robot ships running **`no_nav`**. The entire difference between the profiles is
five commented-out lines in `default_apps`:

```diff
-    # - slam              +    - slam
-    # - map_manager       +    - map_manager
-    # - perception        +    - perception
-    # - pnc               +    - pnc
-    # - auto_integrated   +    - auto_integrated
```

All five apps are fully defined in the `apps:` catalog and their binaries are on
disk. Autonomous navigation is gated by a profile switch, not by absent software.

**Two notes on this.** First, flipping it runs *AgiBot's* Faster-LIO — their paid
product, and a licensing question for the robot's owner, not a technical one.
Second, and more to the point: **it is not the path to our goal.** We want our own
algorithm in that slot. What we actually need is already running in `no_nav` —
`hal_sensor_orin` publishes the sensors regardless.

Currently active apps: `orbbec_camera`, `hal_sensor_orin`, `drp`, `ota`,
`housekeeper`, `hds_slave`, `hds_master`, `atop`, `cobridge`, `ec`, `dm`.

### The sensor HAL

`/agibot/software/hal_sensor_orin/bin/aima-hal_sensor-app-main`, config selected by
`AGIBOT_SOC_INDEX` in `em_run.sh` (soc1 = `1` → `cfg/hal_sensor_module_config_orin.yaml`).

```yaml
lidar_module:
  global:
    timeout_usec: 500000
    pcap_path: "/data/lidar_capture.pcap"
    use_lidar_clock: false
    data_source: 0          # 0 = online lidar, 1 = rosbag, 2 = pcap
  modules:
    - id: "chest_lidar"
      type: E1R
      ip_address: "10.11.1.100"
      msop_port: 6699
      difop_port: 7788
      topic_namespace: "/aima/hal/sensor/lidar_chest_front"
      frame_id: "lidar_chest_front"
      imu_frame_id: "lidar_imu_chest_front"
      range_min: 0.1
      range_max: 150.0
```

Note `data_source` — the HAL can replay from a **rosbag or a pcap** instead of the
live sensor. That is a supported offline development path.

## The vendor SLAM

`/agibot/software/nav/bin/slam`, launched by
`/agibot/software/nav/scripts/slam/start_slam.sh`. Config:
`nav/config/slam/slam_config.yaml` (AimRT wiring) +
`nav/config/slam/paramsE1R.yaml` (algorithm).

```yaml
frontend_type: fasterlio     # options: lio-sam / fasterlio
enable_backend: true
enable_balm: true            # BALM bundle adjustment
enable_lidar_loop: true
ivox_grid_resolution: 0.5
ivox_nearby_type: 18         # iVox = Faster-LIO's signature structure
point_filter_num: 3
max_iteration: 5
filter_size_surf: 0.25
filter_size_map: 0.5
```

It is **Faster-LIO** with a BALM backend, LiDAR loop closure, NDT-OMP localisation
against a prior map, branch-and-bound relocalisation, and a TensorRT VPR model
(`orin_vpr_fp16.engine`). A complete, serious stack.

Operationally: the SLAM process pins its main thread to **CPU cores [5,6,7]** (of
the Orin's 8) and opens HTTP 50001 / TCP 51001 / UDP 52001.

## The integration contract

This is the whole point of the recon. The vendor's `soc0_task_manager` **already
subscribes** to `/slam/localization/odometry` and `/slam/mapping/odometry`, and with
the `no_nav` profile active **nothing publishes them** (`Publisher count: 0,
Subscription count: 1`). The slot is vacant and well-defined.

**Subscribe:**

| Topic | Type |
|---|---|
| `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud` | `sensor_msgs/msg/PointCloud2` |
| `/aima/hal/sensor/lidar_chest_front/imu` | `sensor_msgs/msg/Imu` |
| `/aima/mc/leg_odometry` | `nav_msgs/msg/Odometry` |

**Publish:**

| Topic | Type |
|---|---|
| `/slam/localization/odometry` | `nav_msgs/msg/Odometry` |
| `/slam/mapping/odometry` | `nav_msgs/msg/Odometry` |
| `/slam/lidar_odom` | `nav_msgs/msg/Odometry` |
| `/tf` | `tf2_msgs/msg/TFMessage` |
| `/heartbeat/loc_state` | liveness (MQTT + ROS 2) |

### Measured subscriber QoS (2026-10-12)

Probed live from both soc1 and soc0, with retries:

| Topic | Publishers | Subscribers | Reliability | Durability |
|---|---|---|---|---|
| `/slam/localization/odometry` | 0 | 1 | BEST_EFFORT | VOLATILE |
| `/slam/mapping/odometry` | 0 | 1 | BEST_EFFORT | VOLATILE |
| `/slam/lidar_odom` | 0 | 1 | BEST_EFFORT | VOLATILE |

So we publish **RELIABLE + TRANSIENT_LOCAL**: a RELIABLE writer also satisfies
BEST_EFFORT readers and a TRANSIENT_LOCAL writer also satisfies VOLATILE readers, so
that is the strictly most compatible choice and survives a stricter subscriber
appearing later. (Lesson 2 in reverse — a mismatch here fails silently.)

**Two corrections to the claim above.** This document previously stated that
`soc0_task_manager` subscribes to `/slam/localization/odometry`. What is actually
measured is that the subscriber on that topic is **`soc1_drp_ros2_node3065`** — the
vendor's *recorder*. `/soc0_task_manager3345` does appear in `ros2 node list`, so it is
running, but repeated `ros2 node info` calls from both panels failed to enumerate its
subscriptions (cross-panel discovery here is intermittent and asymmetric: the node was
visible from soc1 on one attempt and from neither on later ones). **Whether
`task_manager` consumes these topics is unconfirmed.** What is confirmed is that the
slot is vacant — nothing publishes — and that a vendor recorder is listening, which
conveniently means anything we publish lands in the vendor's own bags.

Second: **`/heartbeat/loc_state` is not a plain ROS 2 topic.** The only heartbeat on
the bus is `/ota/gateway/heartbeat/pb_3Aaimdk_2Eprotocol_2EOTAGatewayHeartbeatChannel`
with type `ros2_plugin_proto/msg/RosMsgWrapper` — an AimRT protobuf channel. Producing
it needs the aimdk wrapper encoding, which we have not implemented. Not required for
publishing odometry.

`/aima/mc/leg_odometry` publishes at **~167 Hz even while the robot is idle and
damped** — it does not require the robot to be walking.

> **This corrects an earlier conclusion in this document's history.** We first
> recorded that leg odometry "only flows once walking", because `ros2 topic hz`
> showed nothing. That silence was our own tooling — stale daemon plus a RELIABLE
> subscriber against a BEST_EFFORT publisher (Lessons 1 and 2) — not robot state.
> Recording the topic into a bag with correct QoS produced 3589 messages in 21.5 s.
> When a measurement disagrees with your mental model of the robot, suspect the
> measurement first; here the same root cause produced two wrong conclusions.

### Point cloud format

```
x          float32   offset 0
y          float32   offset 4
z          float32   offset 8
intensity  float32   offset 16
ring       uint16    offset 20
timestamp  float64   offset 24     <- per-point timestamp
point_step 32   width ~24583   height 1   is_dense true   frame_id lidar_chest_front
```

This is the Velodyne-style layout FAST-LIO / Faster-LIO consume natively, and it
**includes a per-point timestamp**, so motion deskewing is available. ~786 KB per
message, published at **10.0 Hz**.

### Per-point timestamp semantics (measured, not assumed)

> `timestamp` is **float64 nanoseconds, relative to scan start**.
> `header.stamp` is the **scan start time**.

Measured from a recorded bag:

```
cloud 0:  header 1791266255.515525   pt ts [   498000 .. 95176000 ]
cloud 1:  header 1791266255.615349   dt from prev header = 99.824 ms
cloud 2:  header 1791266255.715364   dt from prev header = 100.015 ms
```

The point span is ~94.8e6, which is 94.8 ms in nanoseconds — one 10 Hz scan period.
This confirms `relative_cloud_pt_time: true` in `paramsE1R.yaml`.

**Integration consequence:** FAST-LIO's Velodyne handler expects a `time` field in
**seconds** relative to scan start. The conversion is one multiply:

```
time_seconds = timestamp * 1e-9
```

No absolute-epoch conversion and no sign flip. The field is also *named*
`timestamp` (float64) where FAST-LIO expects `time` (float32) and Ouster-style
drivers expect `t` (uint32), so a small republisher or a patched preprocess is
needed — but the maths is trivial.

## Factory calibration — do not re-derive this

From `paramsE1R.yaml`, the `mapping:` block (see Lesson 5 before using any other
block in that file):

```yaml
# T_il : lidar -> (the LiDAR's own) IMU
extrinsic_T: [ 0.00427, -0.01575, -0.01121 ]
extrinsic_R: [  0.005948, -0.999979,  0.002737,
                0.000525,  0.002741,  0.999960,
               -0.999982, -0.005946,  0.000542 ]
extrinsic_est_en: false        # vendor trusts it enough not to re-estimate online

# IMU noise (comments indicate kalibr-derived)
acc_cov:   0.1       gyr_cov:   0.01
b_acc_cov: 0.0001    b_gyr_cov: 0.0001

# T_odom_lidar : leg-odometry frame -> lidar
Tol: [ 1, 0, 0, 0.094027,
       0, 0, 1, 0.0,
       0,-1, 0, 0.18159,
       0, 0, 0, 1 ]
```

`extrinsic_R` is a near-perfect axis permutation (≈ `[0,-1,0; 0,0,1; -1,0,0]`) with
sub-degree corrections — what a real factory calibration looks like.

**Independent cross-check:** the HAL reads an extrinsic from the device itself over
DIFOP and logs it at startup:

```
parser_e1r.cpp:360  IMU TF Static Transform: t(-0.011, 0.004, 0.016),
                    q(0.500910, -0.501071, -0.498764, 0.499250)
```

That quaternion is ≈ the same axis permutation. Two independent sources agree.

### The static frame tree (from `/tf_static`)

```
base_link          -> pelvis                    identity
pelvis             -> imu_in_pelvis_link        (+0.0239, -0.0002, +0.0417)
torso_link         -> imu_in_torso_link         (-0.0249, +0.0020, +0.1059)
torso_link         -> lidar_chest_front         (+0.1026, +0.0000, +0.1816)
lidar_chest_front  -> lidar_imu_chest_front     (-0.0113, +0.0043, +0.0157)
head_pitch_link    -> imu_in_head_link          (+0.0260, -0.0001, +0.0176)
head_pitch_link    -> rgb_head_center           (+0.0684, -0.0002, +0.0500)
head_pitch_link    -> rgb_head_rear             (-0.0834, +0.0003, +0.0000)
head_pitch_link    -> rgbd_head_front           (+0.0576, -0.0112, -0.0484)
head_pitch_link    -> stereo_head_front         (+0.0680, +0.0298, +0.0500)
stereo_head_front  -> stereo_head_front_right   (-0.0594, +0.0013, -0.0010)
stereo_head_front  -> stereo_imu_head_front     identity
```

Note `pelvis` ↔ `torso_link` is **not** static — it is driven by the waist joint and
arrives on dynamic `/tf` at 48 Hz. Record `/tf` as well as `/tf_static`.

**Third independent confirmation of the LiDAR→IMU extrinsic.** Three sources, three
conventions, same transform:

| Source | Value |
|---|---|
| `/tf_static` | `(-0.0113, +0.0043, +0.0157)` |
| HAL log (read from device DIFOP) | `(-0.011, 0.004, 0.016)` |
| `paramsE1R.yaml` `extrinsic_T` | `(0.00427, -0.01575, -0.01121)` — same magnitudes, permuted axes |

One discrepancy worth noting: `/tf_static` puts `torso_link -> lidar_chest_front` at
x = **0.1026**, while `paramsE1R.yaml`'s `Tol` has x = **0.094027** (z matches exactly
at 0.1816). An 8.6 mm difference — most likely because `Tol` is odom→lidar rather than
torso→lidar, but do not assume the two frames are interchangeable.

### `leg_odometry` is already in the LiDAR IMU frame

```
header.frame_id = "leg_odom"   child_frame_id = "lidar_imu_chest_front"
```

The vendor already transforms leg odometry into the LiDAR IMU frame, so it can be fed
to a LIO backend as a DR prior **without applying any extrinsic**. Convenient, and easy
to get wrong if you assume it is at `base_link`.

Other assets:
- URDF: `/agibot/data/info/etc/body/basic/urdf/model.urdf_1`
- VPR model: `nav/config/slam/orin_vpr_fp16.engine`
- Camera intrinsics (QR module): `fx 903.52, fy 903.94, cx 656.0, cy 366.0` (1280×720)

## DDS configuration

Fast DDS, **domain 0**, discovery multicast `239.255.0.1:7400`, user traffic on
`7410–7433+`. Profile: `/agibot/software/entry/cfg/ros_dds_configuration.xml`.

```xml
<interfaceWhiteList>
  <address>10.0.1.41</address>      <!-- develop0 ONLY -->
</interfaceWhiteList>
<!-- SHM segment 33554432, UDP send/recv buffers 10388608 -->
```

**Consequence for your workflow:** vendor publishers advertise only on `develop0`.
Your laptop on WiFi (`192.168.4.x`) **cannot join this DDS graph**. So:

- develop and run nodes **on soc1**,
- record bags on soc1 and `scp` them off for offline algorithm work.

(A route to `10.0.1.0/24` via soc1 could change this later. Not needed yet.)

---

# Datasets

Bags live in `data/bags/` (gitignored). Analyse any of them with
`tools/analyze_bag.py <bag>` — continuity, IMU dynamics, trajectory, frames, sync.

## `walk_20261007_102515` — the primary dataset

2:10 of walking, 1.2 GiB, 321,371 messages, all 10 topics. **Verified good.**

| Check | Result |
|---|---|
| Point clouds | 1297 @ **10.00 Hz**, dt sd **0.23 ms**, **0 dropped scans** |
| Cloud width | 24547–25928 (mean 25416) |
| Per-point ts span | 94.68 ms per 100 ms scan — consistent with ~5 ms inter-scan dead time |
| LiDAR IMU | 25932 @ 199.9 Hz |
| Body IMUs | 64842 / 64851 @ 500.0 Hz |
| Leg odometry | 22040 @ 169.9 Hz |
| `/tf` | 6245 @ 48.2 Hz; `/tf_static` 3 latched |
| Clock alignment | cloud/IMU/odom all start within **52 ms** — one PTP timebase, confirmed in data |

**Trajectory:** ~**19.2 m travelled** (speed-integrated) in a **5.43 × 5.45 m** area,
moving 83.2 % of samples, mean 0.148 m/s, max 0.775 m/s. It wanders out and returns:
0.74 m from start at t=60 s and **0.15 m at t=119.7 s** — a real **loop-closure
opportunity**, revisited twice.

**Walking dynamics** (matches the independent vendor-bag measurement closely, so the
numbers are reproducible):

| | LiDAR IMU | Torso IMU |
|---|---|---|
| `\|a\|` mean / sd | 9.936 / 2.370 | 9.973 / 2.465 |
| `\|a\|` min / max | 2.957 / 27.916 | 2.751 / 29.477 |
| `\|w\|` max | 3.291 rad/s | 3.756 rad/s |
| Δ`\|a\|` p99 / max | 2.983 / 9.321 | 1.944 / 5.843 |

The LiDAR IMU sees **sharper transients** than the torso IMU (Δ`|a|` p99 2.983 vs
1.944) despite similar overall variance — it is mounted closer to the impact path.
Since that is the IMU your LIO uses, treat it as the harsher of the two.

### Caution: `leg_odometry` path length is not distance travelled

Naively summing position deltas gives **64.47 m**, against 19.2 m of actual travel and
3.08 m net. That is **not** noise — downsampling from 170 Hz to 2 Hz only reduces it to
53.32 m, so it is real low-frequency motion. The cause is gait: the odometry is
expressed at the chest IMU, which physically oscillates **17.7 cm peak-to-peak
vertically at 1.79 Hz** (the step frequency).

Use the twist (`speed × time`) for distance travelled; use the pose as a DR prior,
which is what a LIO backend wants anyway.

## `office_corridor_02` — the corridor dataset

4 minutes, 2.2 GiB, 590,173 messages, recorded detached over the robot's own AP.
**Clean capture, but Point-LIO fails on it — see below.**

| Check | Result |
|---|---|
| Point clouds | 2383 @ **10.00 Hz**, dt sd **0.21 ms**, **0 dropped** |
| LiDAR IMU | 47,668 @ 200 Hz |
| Clock alignment | cloud/IMU/odom within **158 ms** |
| Extrinsics + frame tree | identical to `walk_20261007_102515` (calibration stable across sessions) |

**Coverage is much better than the first bag:**

| | `walk_20261007_102515` | `office_corridor_02` |
|---|---|---|
| XY extent | 5.4 x 5.4 m | **17.6 x 17.5 m** |
| Max distance from start | 3.9 m | **18.9 m** |
| Travelled (speed-integrated) | ~19 m | **~31 m** |
| Returns to start | 0.15 m | 1.84 m @ t=206 s |
| **Median point range** | 3.40 m | **1.92 m** |
| Max range seen | 12.8 m | 20.3 m |

The corridor is *narrower* than the room in sensor terms: median range dropped to
1.92 m (per-scan medians as low as 0.67 m) even though the sensor saw 20.3 m down the
corridor at times.

## `static_20261006_095735`

21.5 s, 179 MiB, stationary baseline. Useful as the noise floor: `|a|` sd 0.004 m/s²
against 2.4 while walking.

## `vendor_walk_20261006/`

Two vendor `drp` MCAP segments (516 MiB) covering a 10:17–10:19 walk, pulled before
the rolling buffer discarded them. Contains the 200 Hz LiDAR IMU, but the LiDAR only
as undecoded `LidarRawData` packets, and no `leg_odometry`/`/tf`. Superseded by
`walk_20261007_102515`; kept as an independent cross-check.

---

# Vendor continuous recording (`drp`)

The `drp` app runs in the **active `no_nav` profile** and continuously records
rolling MCAP bags to `/agibot/data/bag/`. This is free data for every run you do —
but it does **not** cover everything, so read the gaps before relying on it.

| Stream | Panel | Retention | Key contents |
|---|---|---|---|
| `hal_sensor` | soc1 | **4 GB** (~27 min) | `lidar_raw_data`, `lidar_chest_front/imu` @200 Hz, `touch_head`, 2× `camera_info` |
| `rt_control_link` | soc0 | **9 GB** | all joint `state`+`command` (leg/arm/waist/head/hand), **`imu/torso`**, **`imu/chest`**, `mc/rl/debug`, `mc/common/state` |
| `external_control_link` | soc0 | 1 GB | `mc/body_pose`, `mc/locomotion/velocity`, `teleop_bridge/vr_data` |
| `software` | all | 4 GB | diagnostics / process info only |

Config: `/agibot/software/drp/bin/cfg/lx2501_3/<soc>/*.yaml`
(`lx2501_3` matches `param/info/project_id`).

### What the vendor does NOT record

- **`/aima/mc/leg_odometry`** — recorded nowhere.
- **`/tf` and `/tf_static`** — recorded nowhere.
- **`PointCloud2`** — see below; only raw packets are stored.

Those three gaps are exactly why we still need our own recorder.

### Retention is a rolling buffer — copy promptly

`hal_sensor` keeps ~4 GB in 256 MB segments of ~108 s each: roughly **27 minutes of
history**. Data older than that is gone. After any run worth keeping, copy the
covering segments off immediately.

```bash
ls -la /agibot/data/bag/hal_sensor/aimrtbag_*/        # find segments by timestamp
scp soc1:/agibot/data/bag/hal_sensor/<dir>/<seg>.mcap data/bags/
ros2 bag info -s mcap <file>.mcap                     # note: -s mcap
```

### `lidar_raw_data` is raw packets, not points

```
# aimdk_msgs/msg/LidarRawData
MessageHeader header
uint8[] msop_data     # raw MSOP bytes, unparsed
uint8[] difop_data    # raw DIFOP bytes
```

~232 KB/message at 10 Hz, versus 786 KB for the decoded `PointCloud2`. To get points
back there are two routes:

1. **Replay through the vendor HAL.** `hal_sensor_module_config_orin.yaml` has
   `data_source: 1` (rosbag) alongside `0` (online) and `2` (pcap). Copy the config
   to `/home/run/slam_ws/`, point it at the bag, and run
   `aima-hal_sensor-app-main --cfg_file_path=<our copy>`. Nothing vendor-owned is
   modified. **Untested so far.**
2. **Parse MSOP ourselves** — the format is known (1200-byte payloads, magic
   `55 aa 5a a5`), but this is strictly more work than route 1.

---

# Recording bags

## Recording out of WiFi range (detached mode)

When the robot walks out of range of the office WiFi, connect the laptop to **the
robot's own access point** and record detached, so the recording survives the link
dropping entirely.

### The robot's AP

`hostapd` runs on **soc0**, serving `hotspot0` at `192.168.88.88`, DHCP
`192.168.88.100–200`. The recorder runs on **soc1**, which is on a different subnet
(`10.0.1.41`) — and **soc0 has `ip_forward=0`**, so `10.0.1.x` is *not* IP-routable
from the hotspot.

**ProxyJump works regardless**, because soc0's sshd opens the connection to soc1
itself rather than routing packets. `~/.ssh/config` has `soc0ap` / `soc1ap` / `soc2ap`
entries for this. Select them with `X2_HOST`:

```bash
X2_HOST=soc1ap ./record_walk.sh --list
```

### The walk

```bash
# 1. join the robot's AP, then start recording and walk away
X2_HOST=soc1ap ./record_walk.sh --detach -n office_corridor_01 --max 900

# 2. ... walk the robot. The link may drop; recording continues on the robot. ...

# 3. back in range (AP or office WiFi — either works)
X2_HOST=soc1ap ./record_walk.sh --list      # is it still running? how big?
X2_HOST=soc1ap ./record_walk.sh --stop      # stop it
X2_HOST=soc1ap ./record_walk.sh --fetch     # verify, copy here, delete there
```

`--fetch` with no name reads `.rec.name` from the robot, so you do not have to
remember what you called it. It refuses to delete the robot's copy unless the local
copy matches byte-for-byte, and refuses outright if the bag contains zero point clouds.

### The watchdog

`--detach` arms an auto-stop on the robot (`--max`, default 1800 s). The recorder
writes **~12 MB/s**, so an unattended run that is never stopped would eventually fill
the disk. With 383 GB free that is ~9 hours of headroom, but the watchdog means a
forgotten recording stops by itself rather than filling the disk. Verified: it fires.

Set `--max` a bit longer than you expect to walk; stopping early costs nothing.

## The easy way: `./record_walk.sh`

Run it **on your PC**. It starts the recorder on soc1, waits while you walk the
robot, stops cleanly, verifies the bag, and copies it here.

```bash
./record_walk.sh                      # start, walk, press ENTER to stop
./record_walk.sh -d 120               # record exactly 2 minutes
./record_walk.sh -n straight_line_01  # name it
./record_walk.sh -k                   # keep the bag on the robot too
./record_walk.sh -V                   # also pull the vendor drp .mcap segments
./record_walk.sh -h                   # all options
```

**Typical session:**

```
$ ./record_walk.sh -n walk_01
==> Preflight
  ok  ssh to soc1
  ok  hal_sensor running
  ok  point cloud publisher present
  ok  disk: 383000 MB free (need ~5120 MB)
==> Validating topics
  ok  10 topics will be recorded
WARNING: dropped: /aima/mc/body_pose (type aimdk_msgs/msg/McBodyPose not loadable)
==> Starting recorder on soc1
  ok  recorder pid 14812, subscribed to 10/10 topics

  RECORDING — walk the robot now.
  Motors are torque-enabled; keep clear of the legs.
  Press ENTER when the walk is finished...
```

then, after you press ENTER, it prints a per-topic count/rate table, refuses to
continue if **zero** point clouds were captured, and copies the bag to `data/bags/`.

**What it records** (10 topics, all verified working):

| Topic | Type | Rate |
|---|---|---|
| `lidar_chest_front/lidar_pointcloud` | `sensor_msgs/PointCloud2` | 10 Hz |
| `lidar_chest_front/imu` | `sensor_msgs/Imu` | 200 Hz |
| `imu/torso/state`, `imu/chest/state` | `sensor_msgs/Imu` | ~497 Hz |
| `mc/leg_odometry` | `nav_msgs/Odometry` | 168 Hz |
| `joint/leg/state`, `joint/waist/state` | `aimdk_msgs/JointStateArray` | ~497 Hz |
| `mc/locomotion/velocity` | `aimdk_msgs/McLocomotionVelocity` | 48 Hz |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | 46 Hz / latched |

Safety checks it performs, each because of a real failure we hit:

- aborts if `hal_sensor` is down or the cloud has no publisher (retries 3×);
- aborts if disk is short;
- **validates every topic's type before recording** — see [Lesson 9](#lesson-9-one-unloadable-type-poisons-the-whole-recording);
- **aborts if zero point clouds landed** — the QoS trap in [Lesson 2](#lesson-2-qos-best_effort-vs-reliable);
- verifies byte-for-byte size after copying before deleting from the robot;
- stops the remote recorder even if you Ctrl-C the script.

Note `-d N` records slightly longer than N: there is a ~6 s settle before the
countdown plus drain time at the end. Harmless pre-roll.

## Doing it by hand

Our workspace on soc1 is **`/home/run/slam_ws/`** (`/home/agi` is not writable by
`run`; `/agibot/` is vendor-managed and OTA-updated — keep out of both).

```
/home/run/slam_ws/qos_override.yaml   QoS overrides (mandatory, see below)
/home/run/slam_ws/bags/               recordings
/home/run/slam_ws/ts_probe.py         per-point timestamp analysis
```

## The QoS override is not optional

`ros2 bag record` subscribes **RELIABLE** by default. Every sensor topic here is
**BEST_EFFORT**. Without an override you get a bag containing **zero point clouds**,
with no error message. `/home/run/slam_ws/qos_override.yaml`:

```yaml
/aima/hal/sensor/lidar_chest_front/lidar_pointcloud:
  history: keep_last
  depth: 200
  reliability: best_effort
  durability: volatile
/aima/hal/sensor/lidar_chest_front/imu:
  history: keep_last
  depth: 2000
  reliability: best_effort
  durability: volatile
# ... same shape for the body IMUs, leg_odometry and /tf ...
/tf_static:
  history: keep_last
  depth: 100
  reliability: reliable
  durability: transient_local      # transient_local to receive the latched messages
```

A BEST_EFFORT **reader** matches both BEST_EFFORT and RELIABLE writers, so it is the
safe default for everything except `/tf_static`, where `transient_local` is what
actually delivers the already-latched transforms. (Only `leg_odometry` is actually
published BEST_EFFORT — see the correction in Lesson 2 — but a permissive reader costs
nothing and protects against the vendor changing a QoS profile.)

Confirm the override took effect — the recorder logs one line per topic:

```
[rosbag2_recorder]: Overriding subscription profile for /aima/hal/...
```

## Command

```bash
source /opt/ros/humble/setup.bash          # NOTE: do this with `set +u`, see Lesson 8
export FASTRTPS_DEFAULT_PROFILES_FILE=/agibot/software/entry/cfg/ros_dds_configuration.xml
cd /home/run/slam_ws/bags

ros2 bag record -o "static_$(date +%Y%m%d_%H%M%S)" \
  --qos-profile-overrides-path /home/run/slam_ws/qos_override.yaml \
  /aima/hal/sensor/lidar_chest_front/lidar_pointcloud \
  /aima/hal/sensor/lidar_chest_front/imu \
  /aima/hal/imu/torso/state \
  /aima/hal/imu/chest/state \
  /aima/mc/leg_odometry \
  /tf /tf_static
```

## Measured rates and cost

From `static_20261006_095735` (21.46 s, 30,440 messages, 179 MiB):

| Topic | Count | Rate |
|---|---|---|
| `lidar_chest_front/lidar_pointcloud` | 215 | **10.0 Hz** |
| `lidar_chest_front/imu` | 4293 | **200.0 Hz** |
| `/aima/hal/imu/torso/state` | 10672 | 497.2 Hz |
| `/aima/hal/imu/chest/state` | 10676 | 497.4 Hz |
| `/aima/mc/leg_odometry` | 3589 | **167.2 Hz** |
| `/tf` | 992 | 46.2 Hz |
| `/tf_static` | 3 | latched |

**Storage: ~8.3 MB/s ≈ 500 MB/min ≈ 30 GB/hr.** soc1 has 384 GB free, so roughly
12 hours of recording capacity — but bags should be copied off and deleted promptly.

Copying off runs at ~10.5 MB/s over WiFi (179 MiB in 17 s), marginally faster than
the generation rate. Copy after recording; do not try to stream live.

```bash
scp -r soc1:/home/run/slam_ws/bags/<name> data/bags/
```

`data/bags/` is gitignored.

---

# Choosing an algorithm

We do not need to write a SLAM frontend from scratch to get a proof of concept. The
cloud format is the Velodyne-style layout the whole FAST-LIO family consumes, and
the vendor's own choice (Faster-LIO) is open source, so their tuned parameters in
`paramsE1R.yaml` map onto a stock build.

| Candidate | Verdict |
|---|---|
| **KISS-ICP** | Best first step. ROS 2 native, LiDAR-only, no IMU, no extrinsics, minimal config. Proves the data pipeline end to end. Not the final answer. |
| **Point-LIO** | **Start here for the real PoC.** Built for exactly this regime: it drops the fixed-scan-period assumption and treats IMU readings as measurements of state rather than propagation inputs, which is what 3 g footfall transients at 200 Hz demand. See [Walking dynamics](#walking-dynamics-measured-2026-10-06) for the evidence. |
| **FAST-LIO2** | Well-proven baseline; uses the factory extrinsics and kalibr noise params directly. But its propagation assumes the IMU adequately samples motion between scans — strained here at 20 samples/scan with 3 g transients. Worth running as a comparison, not as the first choice. |
| **Faster-LIO** | What the vendor runs. Use it to reproduce their baseline and compare. |
| **LIO-SAM** | **Not compatible as-is.** Requires a 9-axis IMU with valid orientation; ours is 6-axis with `orientation = (0,0,0,1)` and zero covariance. The vendor's dead `agi_sam:` block specifies `imuType: 1 #9-axis` and they chose `fasterlio` instead — same constraint. |

Whatever is chosen needs the `timestamp` -> `time` adapter described above.

---

# Running Point-LIO

Working end-to-end on `walk_20261007_102515`. Everything lives in `slam_ws/`.

## Build

```bash
./tools/bootstrap_slam_ws.sh            # clone if needed, patch, build
./tools/bootstrap_slam_ws.sh --fresh    # also wipe build/ install/ log/ first
```

That is the whole build. It clones upstream, applies our patch, builds, and verifies
both executables exist. Takes ~40 s from nothing.

**Why a script and not instructions:** `slam_ws/src/point_lio_ros2/` is a third-party
clone and is **gitignored**, as are `build/`, `install/` and `log/`. A `git clean -xdf`
therefore deletes all of them. Nothing in there is authored by us, so it should be
reproducible with one command rather than remembered. (This already happened once.)

The script refuses to run if `slam_ws/src/x2_cloud_adapter/` is missing — **that** one
is ours and is not reproducible from upstream, so recover it from git.

**The patch exists** because upstream's `CMakeLists.txt` does
`find_package(pcl_ros REQUIRED)` while **nothing in `src/` includes `pcl_ros`**. Rather
than `apt install ros-humble-pcl-ros` (which needs root), we comment out the three
references. `patches/point_lio_ros2.patch` is a `git diff`, applied with
`-p1`. The script fails loudly if it does not apply, rather than building something
unexpected.

No other system packages are needed — `libpcl-dev`, `pcl_conversions` and
`libeigen3-dev` are already present.

### What is and is not recoverable

| Path | In git? | If deleted |
|---|---|---|
| `slam_ws/src/x2_cloud_adapter/` | **should be** | **not recoverable** — ours |
| `tools/`, `patches/`, `record_walk.sh`, `README.md` | **should be** | not recoverable |
| `slam_ws/src/point_lio_ros2/` | ignored | `./tools/bootstrap_slam_ws.sh` |
| `slam_ws/{build,install,log}/` | ignored | `./tools/bootstrap_slam_ws.sh --fresh` |
| `data/bags/`, `results/` | ignored | **not recoverable** — re-record on the robot |

`data/bags/` is gitignored and `.gitignore` also lists `*.db3`/`*.mcap`, so
`git clean -xdf` **will delete recorded bags**. They are large and cannot be
regenerated without the robot. Back them up outside the repo before any aggressive
clean.

## Run

```bash
./tools/run_point_lio.sh data/bags/walk_20261007_102515            # headless
./tools/run_point_lio.sh data/bags/walk_20261007_102515 --rviz     # with RViz
./tools/eval_trajectory.py results/<name>_pointlio data/bags/<name>
```

Output lands in `results/<bagname>_pointlio/` as a bag of `/aft_mapped_to_init`
(`nav_msgs/Odometry`) and `/path`.

## `x2_cloud_adapter` — why it is needed

Point-LIO's Velodyne handler expects `velodyne_ros::Point`, which is the **same 32-byte
stride** as the vendor cloud but with **`time` and `ring` swapped**:

```
vendor  : x,y,z(f32) intensity(f32@16) ring(u16@20)  timestamp(f64@24)
velodyne: x,y,z(f32) intensity(f32@16) time(f32@20)  ring(u16@24)
```

and the per-point value must become **float32 seconds** rather than float64
nanoseconds. `slam_ws/src/x2_cloud_adapter` does exactly that and nothing else. It
resolves field offsets **by name at runtime**, so a vendor firmware change produces a
clear error instead of silently garbled geometry.

## Config choices that are not the stock defaults

`slam_ws/src/x2_cloud_adapter/config/x2_ultra.yaml`. Four of these matter a great deal:

| Parameter | Stock | Ours | Why |
|---|---|---|---|
| `satu_acc` | 30.0 | **40.0** | Walking peaks reach **29.5 m/s²**. With `check_satu: true`, the stock value makes Point-LIO discard real footfall impacts as saturated IMU readings. We verified the IMU is not actually saturating (mean \|a\| stays at g). |
| `scan_line` | 32 | **96** | The E1R reports `ring` 0–95. Too small risks an out-of-bounds write into `is_first[layer]` on the no-offset-time path. |
| `imu_time_inte` | 0.01 | **0.005** | IMU is 200 Hz, not 100 Hz. |
| `blind` | 2.0 | **0.5** | Observed point range is 1.05–12.8 m indoors; 2.0 discards much of a small room. |
| `timestamp_unit` | 2 (µs) | **0 (s)** | The adapter emits seconds. |

Noise terms (`b_acc_cov`, `b_gyr_cov`, `gyr_cov_input`, `acc_cov_input`, `plane_thr`)
and the extrinsics are taken from the vendor's own `paramsE1R.yaml`. The vendor runs
Faster-LIO, which shares FAST-LIO's `extrinsic_T`/`extrinsic_R` convention
(LiDAR→IMU), so their numbers transfer directly.

## Results on `walk_20261007_102515`

> **Read the reproducibility section below before quoting any number from here.**
> The first two runs of the same bag with the same binaries produced wildly different
> trajectories.

| Run | Poses (of 1297 clouds) | Return-to-start | z drift at end |
|---|---|---|---|
| `--rate 2.0` | 1146 | **0.251 m** (≈0.097 m drift) | −0.001 m |
| `--rate 1.0` | 1115 | **11.701 m** (diverged) | +1.681 m |

The robot physically returned to within 0.153 m of its start at t=119.7 s, so the
first run corresponds to ~0.097 m of drift over 120 s and ~19 m travelled (~0.5 %) —
and the second to complete divergence.

**Do not compare the x/y extents of the two trajectories directly.** Point-LIO's world
frame is gravity-aligned with an arbitrary yaw at initialisation, while `leg_odom` has
its own yaw convention, so the two are rotated relative to each other. The
return-to-start metric is rotation-invariant, which is why it is the one quoted.
A proper comparison needs Umeyama alignment — not yet done.

## Reproducibility: SOLVED by a deterministic harness

**Use `./tools/run_point_lio_det.sh` for all evaluation and tuning.** Repeated runs
are now bit-identical, and it is ~9x faster than real-time replay.

```bash
./tools/run_point_lio_det.sh data/bags/walk_20261007_102515 det_1
./tools/eval_trajectory.py results/det_1 data/bags/walk_20261007_102515
```

Verified across three runs — every shared pose matches exactly:

```
det_2 vs det_3: 1287/1287 identical poses | max diff 0.000e+00 m
det_1 vs det_2: 1287/1287 identical poses | max diff 0.000e+00 m
```

### How it works

Two changes, both required:

1. **`tools/convert_bag.py`** converts the vendor cloud layout to Point-LIO's offline,
   file-to-file, with no DDS. Cached as `<bag>_plio`. This is the same transform
   `x2_cloud_adapter` does live; the adapter remains the on-robot path.
2. **A `bag_path` parameter on Point-LIO** (`patches/point_lio_ros2.patch`). When set,
   the main loop reads the bag in-process and calls its own `standard_pcl_cbk` /
   `imu_cbk` in strict stored order, one message per iteration, single threaded. No
   DDS in the input path at all. `rate.sleep()` is skipped since the loop is
   data-driven, which is where most of the speedup comes from.

`OMP_NUM_THREADS=1` in the runner also removes floating-point non-associativity from
OpenMP parallel reductions.

### What this fixed, measurably

| | DDS replay | Deterministic harness |
|---|---|---|
| Clouds fed | ~1200 of 1297 | **1297 of 1297** |
| Poses out | 1201–1238 | **1287–1292** |
| Wall time | ~130 s | **~15 s** |
| Run-to-run | **~50 % diverged** | **bit-identical** |

The DDS path was also *losing* scans even with RELIABLE QoS and deep queues — it fed
~1200 of 1297. The harness feeds all of them.

### New baseline

With deterministic input, `walk_20261007_102515` gives **1.441 m return-to-start
drift** (reference: robot physically back within 0.153 m), reproducibly. That is worse
than the best lucky DDS run (0.232 m) and better than the worst (13.2 m) — it is
simply the true value for this config, which is what makes it useful.

**Known minor gap:** the *output* is still captured with `ros2 bag record` over DDS,
so the pose count varies by a few at the tail (1292 vs 1287) depending on when the
recorder attaches. Every shared pose is identical, so this does not affect the
estimate — but writing a trajectory file directly from the node would remove the last
bit of nondeterminism from the pipeline.

## Historical: the DDS-replay investigation

Kept because the diagnostic path is instructive, and because the scan-loss and
point-density findings are real and still apply to the live on-robot pipeline.

Six runs of the same bag with the same binaries:

| Run | Rate | Transport | `point_filter_num` | `fov_degree` | Drops | Return-to-start |
|---|---|---|---|---|---|---|
| 1 | 2.0 | lossy | 4 | 180 | yes | 0.097 m |
| 2 | 1.0 | lossy | 4 | 180 | yes | **11.5 m ✗** |
| A | 1.0 | lossless | 4 | 180 | none | 1.172 m |
| B | 1.0 | lossless | 4 | 180 | none | **13.218 m ✗** |
| C | 1.0 | lossless | **1** | **123** | none | **0.232 m** |
| D | 1.0 | lossless | **1** | **123** | none | **6.045 m ✗** |

Two hypotheses were tested and **both were wrong as explanations of the variance**:

1. **Dropped scans.** Point-LIO subscribed with `SensorDataQoS()` (BEST_EFFORT,
   depth 5) and was losing ~180 of 1297 scans. Fixed — both ends are now deep and
   RELIABLE, and the `[rx]` counter confirms 1200 published / 1200 received. **Runs
   still diverge.** Worth keeping regardless: silent scan loss is never acceptable.
2. **Too few points for a narrow FOV.** `point_filter_num: 4` used only ~6.3k of
   25.2k points. Fixed (now 1). This produced the **best** result so far (0.232 m),
   so it is worth keeping — but the very next run with the identical config gave
   6.045 m.

### What the divergence actually looks like

It is a **discrete failure, not accumulating drift**. Run B tracked the reference
within ±0.1 m until t=30 s, jumped to +4.8 m by t=40 s, and never recovered:

```
 t(s) |  runA |d|  runB |d| |  ref |d| |   A-err   B-err
   20 |     3.199     3.149 |    3.245 |  -0.047  -0.096
   30 |     2.673     2.578 |    2.523 |  +0.151  +0.056
   40 |     3.987     8.663 |    3.850 |  +0.136  +4.812   <-- B breaks
```

And **that moment is not exceptional**. Per-10 s windows show t=30–40 has the *lowest*
max speed (0.396 m/s) of any moving window, and below-average peak acceleration and
yaw rate. So the trigger is not dynamics — the filter is marginal throughout and fails
at a semi-random point.

### Remaining suspects (untested)

With scan loss eliminated, the remaining non-determinism is in the replay pipeline
itself:

- **IMU/cloud interleaving.** Replaying over live DDS means the exact set of 200 Hz
  IMU samples bundled with each scan by `sync_packages` depends on thread scheduling.
  Different grouping, different estimate.
- **OpenMP floating-point non-associativity.** Parallel reductions sum in
  scheduling-dependent order. Normally this is last-bit noise, but a filter operating
  near its stability limit amplifies it.

Both are inherent to replaying through DDS. **The fix is a deterministic harness** —
read the bag in-process and feed Point-LIO's callbacks in strict timestamp order with
no DDS in the loop. That is the prerequisite for any further tuning. A cheaper
stopgap worth testing first is replaying at `--rate 0.25` or slower, so each scan's
IMU batch is fully delivered before the next scan arrives.

### Why the sensor makes this hard

Measured from the data, the E1R is **122.8° × 89.1°, forward-facing** — not a 360°
spinner — with **median range 3.40 m** (max 12.8 m) in a 5.4 × 5.4 m room. Facing a
flat wall, translation along the wall and yaw are weakly observable. Combined with 3 g
footfall transients, the estimator has little margin. This is a genuinely hard
configuration, and it argues for a larger, more feature-rich recording environment as
much as for better tuning.

## Earlier finding: the pipeline was losing scans

A single good run does not characterise a SLAM system. Replaying the same bag twice
gave 0.097 m drift once and 11.5 m the next time, which pointed at non-determinism
rather than tuning.

**Cause (suspected, under test):** Point-LIO subscribed to the cloud with
`rclcpp::SensorDataQoS()` — **BEST_EFFORT, depth 5**. At ~786 KB per cloud, a brief
stall silently drops scans. A dropped scan doubles the inter-scan motion, which on a
legged platform with 3 g transients is exactly how a filter diverges. And drops depend
on thread scheduling, so the same input gives different answers run to run.

Both ends are now deep and RELIABLE (`patches/point_lio_ros2.patch` and the adapter),
and Point-LIO logs how many clouds it actually received:

```
[rx] clouds received by Point-LIO: N
```

Compare that against the adapter's published count. **If they differ, scans are being
lost and no trajectory number from that run means anything.**

Also noted while reading `standard_pcl_cbk`: the loop-back guard is broken upstream.

```cpp
if (get_time_sec(msg->header.stamp) < last_timestamp_lidar) { ...; return; }
last_timestamp_lidar = msg->header.stamp.sec;   // only .sec — nanoseconds discarded
```

It compares a full-precision time against one truncated to whole seconds, so it only
fires on a backward jump of more than ~1 s. Not our drop source, but it is not doing
the job it looks like it is doing.

---

# What we learnt

These are the things that cost us time. Each one produced a *confidently wrong*
conclusion before it was understood.

## Lesson 1: the ROS 2 daemon was lying to us

**Symptom.** `ros2 topic list` showed 106 topics. None of them was a point cloud.
`ros2 node list` showed nodes from soc0 and soc2 — but **no soc1 node at all**,
even though soc1's `hal_sensor_orin` was clearly running.

**The wrong conclusion we reached.** That the HAL was publishing only on AimRT's
shared-memory backend and never bridging the cloud to ROS 2 — and therefore that we
would have to sniff UDP 6699 with libpcap or stop the vendor HAL and bind the port
ourselves. We went some distance down this path, reading HAL channel configs and
comparing them against soc2's, looking for a `pub_topics_options` rule that was
filtering the cloud out. There was no such rule. The configs were identical in
shape. That was the clue that the premise was wrong.

**Evidence that contradicted it.** The HAL's own log showed a clean handshake with
the LiDAR:

```
parser_e1r.cpp:206  Lidar Software Version: 3.0.2
parser_e1r.cpp:280  Lidar Serial Number: 3031BEDF37DE
```

and `ss -ulnp` showed the HAL process holding **both** UDP 6699 and 7788. A process
that owns the sockets, parses DIFOP, and logs no errors after startup is not a
process that has failed to publish.

**The actual cause.** `ros2 topic list` and `ros2 node list` query a background
**daemon** that caches the graph. Ours had been started in an earlier session, the
robot's stack had since restarted, and the daemon was serving a stale, partial view.

**The fix.**

```bash
ros2 daemon stop
ros2 topic list --no-daemon
```

Topic count went **106 → 180** immediately, and every LiDAR topic appeared:

```
/aima/hal/sensor/lidar_chest_front/lidar_pointcloud
/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling
/aima/hal/sensor/lidar_chest_front/lidar_raw_data
/aima/hal/sensor/lidar_chest_front/lidar_status
/aima/hal/sensor/lidar_chest_front/imu
```

There was never a blocker. Everything was published, in native ROS 2 types, the
whole time.

**Rule: always pass `--no-daemon` on this robot.** The vendor stack restarts apps
independently of your shell, so the daemon's view goes stale constantly. Also set
`FASTRTPS_DEFAULT_PROFILES_FILE` to the vendor profile so you are looking at the
same DDS configuration they are.

**Transferable heuristic:** when a tool reports absence, verify the absence with a
tool that works differently before theorising about *why* the thing is missing. The
kernel (`ss`), the process table (`ps`) and the application's own log all disagreed
with `ros2 topic list`. Three to one should have ended the argument sooner.

## Lesson 2: QoS BEST_EFFORT vs RELIABLE

**Symptom.** With the daemon problem fixed and the topics visible,
`ros2 topic hz <pointcloud>` printed **nothing at all**. Not a low rate — no output.

**The trap.** A RELIABLE subscriber and a BEST_EFFORT publisher are **incompatible**
under DDS: they never match, so the subscriber receives exactly zero messages and
reports no error. It looks identical to a dead sensor. `ros2 topic hz`, `ros2 topic
echo` and `ros2 bag record` all default to **RELIABLE**.

> **Correction.** An earlier version of this document said "every sensor topic here is
> BEST_EFFORT". **That is wrong.** Verified against the live robot with
> `ros2 topic info -v` and against the recorded `offered_qos_profiles`:
>
> | Topic | Reliability | Durability |
> |---|---|---|
> | `lidar_chest_front/lidar_pointcloud` | **RELIABLE** | TRANSIENT_LOCAL |
> | `lidar_chest_front/imu` | **RELIABLE** | TRANSIENT_LOCAL |
> | `/tf`, `/tf_static` | RELIABLE | VOLATILE / TRANSIENT_LOCAL |
> | **`/aima/mc/leg_odometry`** | **BEST_EFFORT** | TRANSIENT_LOCAL |
>
> So `hz` failing on the *point cloud* was **Lesson 10** (transient discovery failure),
> not QoS — we mis-attributed it. The QoS override is still genuinely required, because
> `leg_odometry` really is BEST_EFFORT and a default RELIABLE recorder silently drops
> it. Right conclusion, wrong reason; the distinction matters when diagnosing the next
> failure. It also matters in reverse: Point-LIO subscribes to IMU **RELIABLE**
> (`create_subscription<Imu>(imu_topic, 200000, ...)`) while its cloud subscriber uses
> `SensorDataQoS` (BEST_EFFORT). Because the vendor IMU is RELIABLE, that happens to
> work — had it been BEST_EFFORT, Point-LIO would have received no IMU at all.

**The fix — add explicit QoS:**

```bash
ros2 topic echo --no-daemon --qos-reliability best_effort --once \
  /aima/hal/sensor/lidar_chest_front/lidar_pointcloud
```

which immediately returned a real message.

**Diagnostic worth remembering:** `ros2 topic info -v` reports
`Publisher count: 1` *regardless* of QoS compatibility, because it reads discovery
data rather than subscribing. So:

> `topic info` shows a publisher **but** `topic hz` shows nothing
> ⇒ suspect QoS mismatch, not a dead publisher.

**This is a live hazard for the next step.** `ros2 bag record` with default QoS will
produce a bag containing **zero point clouds**, and will do so without warning. A
QoS override file is mandatory for recording.

## Lesson 3: Fast DDS floods stdout

Every `ros2` invocation emits hundreds of lines like:

```
2026-10-05 17:22:15.541 [Warning] [38080] [RTPS_WRITER] Adding reader ...
```

These drowned the first `ros2 topic list` entirely — we got a wall of DDS internals
and no topic list. They are interleaved with real output, so filter them:

```bash
ros2 topic list --no-daemon 2>/dev/null | grep -v '\[Warning\]' | grep -v '^20[0-9][0-9]-'
```

## Lesson 4: `sudo` does not apply to shell redirects

This failed with `Permission denied` despite passwordless sudo:

```bash
sudo -n tr '\0' '\n' < /proc/2682/environ      # WRONG
```

The **shell** opens the file for `<`, as your user, before `sudo` ever runs. Correct:

```bash
sudo -n cat /proc/2682/environ | tr '\0' '\n'  # RIGHT
```

`sudo -n` is passwordless for `run` on soc1, which makes `tcpdump`, reading other
users' `/proc` entries, and `ss -ulnp` process attribution all available.

## Lesson 5: `paramsE1R.yaml` contains dead configuration

The vendor's algorithm config is a working file with substantial leftover material.
**Reading the wrong block will give you plausible but wrong extrinsics.**

- The **`mapping:`** block is live — it is what `frontend_type: fasterlio` consumes.
- The **`agi_sam:`** block belongs to the *LIO-SAM* frontend, which is **not in use**.
  It carries its own `extrinsicTrans`/`extrinsicRot` that differ from the live values
  **by a factor of 10** (`0.000427` vs `0.00427`). Easy to grab by mistake.
- `sensor: mid360` in that block refers to a Livox MID-360, not this robot's E1R.
  (A `paramsLivoxIMU.yaml` sits alongside — the stack supports both vendors.)
- Other leftovers: `/home/ccx/Downloads/...` paths, and `/ranger_base_node/odom`,
  which is an AgileX Ranger wheeled base — a different platform entirely.

## Lesson 6: network recon told us the architecture before any file did

Worth repeating as method. Before reading a single config, `ip -br addr` on each
panel established the whole division of labour:

- soc0 had `ethercat0` UP → actuator bus → motion control.
- soc1 had a `sensor0` subnet with one ARP neighbour → perception.
- soc2 had nothing but the panel LAN → neither.

And the LiDAR vendor was identified from **UDP port numbers and a 4-byte payload
magic** (`6699`/`7788`, `55 aa 5a a5`) before any file confirmed `type: E1R`.
On an unfamiliar robot, the wire is often more honest than the filesystem.

## Lesson 7: check uptime before trusting yesterday's notes

The robot was rebooted between sessions (visible as `etime` in `ps`, and as a fresh
timestamp on `/agibot/log/latest/`). PIDs, the DDS graph and the daemon cache all
changed. Startup errors in the HAL log —

```
[Error][4542][lidar_parser.cpp:322] publish timeout
[Error][4543][lidar_parser.cpp:320] receive timeout
```

— looked alarming until we noticed every one was stamped within 2 seconds of
startup and **nothing had been written to the log in the 13 minutes since**. They
were transient startup noise, self-recovered. Check whether a log is still *growing*
before acting on what it says.

## Lesson 8: `set -u` breaks `source /opt/ros/humble/setup.bash`

Our first bag-recording script died immediately after writing its config file, with
exit code 1 and no error message. Cause: the script opened with `set -u`, and ROS 2's
`setup.bash` dereferences unbound variables (`AMENT_TRACE_SETUP_FILES`, `COLCON_*`
and friends). Under `set -u` that is a fatal error, and since we had redirected the
output, it was silent.

The robot's own `x2_recon.sh` already guarded against this — it sources each ROS
distro inside `( set +u; source ... )`, a subshell that both relaxes the check and
prevents the environment leaking between distros. Worth copying that pattern:

```bash
( set +u; source /opt/ros/humble/setup.bash; ... )
```

General form of the mistake: a strictness flag turned a third-party script's benign
habit into a fatal error, and output redirection hid the evidence. When a script dies
early with no output, re-run the first few lines without redirection before
theorising.

## Lesson 9: one unloadable type poisons the whole recording

The most expensive bug in the recording script, and the least obvious.

**Symptom.** A test recording produced 9 topics. `/tf`, `/tf_static` and
`/aima/mc/body_pose` were simply **absent** from the bag — no error at the top
level, no non-zero exit, just missing data.

**What we expected.** We had already tested this: asking rosbag2 to record a topic
whose *package* is not on the ament path produces a polite warning and the topic is
skipped —

```
[WARN] Topic '/aima/hal/joint/leg/state' has unknown type 'aimdk_msgs/msg/JointStateArray'.
       Only topics with known type are supported. Reason: package 'aimdk_msgs' not found
```

so we assumed listing extra topics was harmless.

**What actually happens** when the package *is* found but one message type's
typesupport library is missing:

```
[ERROR] [rosbag2_recorder]: Failure in topics discovery.
Error: Something went wrong loading the typesupport library for message type
       aimdk_msgs/ModuleInfo. Library could not be found.
```

This is **not** a skip. It aborts the discovery loop and retries forever, so every
topic that had not yet been subscribed is never subscribed. One bad topic
(`lidar_status`, type `ModuleInfo`) silently cost us `/tf` — a topic with a
perfectly ordinary `tf2_msgs` type that had recorded fine the day before.

**The fix.** Validate every topic's type *before* recording and drop the bad ones.
`ros2 interface show <type>` predicts it exactly and needs no DDS discovery. The
script now does this and refuses to start if a *required* topic fails.

**Transferable:** we generalised from one observed failure mode ("unknown package →
graceful skip") to a different one ("unloadable type → fatal"). Two superficially
similar errors, opposite consequences. The damage was invisible because the victims
were unrelated topics.

## Lesson 10: every `ros2` call does its own DDS discovery

**Symptom.** A preflight check that had worked moments earlier started failing with
"no publisher on lidar_pointcloud". Running the exact same command by hand printed
`Publisher count: 1`. Re-running the extraction immediately afterwards returned
nothing at all.

**Cause.** It was not a parsing bug and not stderr-vs-stdout — we checked both. Each
`ros2 topic list` / `ros2 topic info` invocation spins up its own DDS participant and
performs a fresh discovery pass. Several in quick succession contend, and one can
simply come back empty. Our script was doing three separate passes for disk, publisher
and type checks, which made an occasional failure near-certain.

**The fix.** One remote call, one `ros2 topic list -t` discovery pass, reuse its
output for every type check, and retry the probes up to 3×.

> On this robot, treat each `ros2` CLI invocation as expensive and unreliable.
> Batch them.

---

# Open questions

- **QoS of the `/slam/*` topics** we need to publish — must match what
  `soc0_task_manager` expects, or it will not receive our poses (Lesson 2, in reverse).
  Not yet inspected.
- **Dead-reckoning fusion.** The measured blocker — see *The blocking limitation*
  above. ZUPT and/or `leg_odometry` fusion, before any more parameter tuning.
- **Tuning against the deterministic baseline** (1.441 m). Now meaningful, since a
  config change can be distinguished from a lucky draw.
- **Trajectory output as a file** rather than a DDS-recorded bag, to remove the last
  few poses of nondeterminism at the tail.
- **E1R accelerometer full-scale range.** Walking peaks hit 3.02 g. If configured at
  ±4 g, a faster gait or stumble clips. Readable from DIFOP or the LiDAR's config.
- **HAL rosbag replay (`data_source: 1`)** — the route from vendor `lidar_raw_data`
  back to `PointCloud2`. Looks designed for this; untested.
- **`em-server` HTTP API** on `0.0.0.0:50080` — presumably how apps are started and
  stopped cleanly. Undocumented so far.
- **Vendor cloud coupling.** `emqx.agibot.com`, the MQTT plugin wired into the SLAM
  module itself, `soc0_cloud_proxy`, `cobridge`. Extent of any backend dependency is
  not yet mapped.
- **Dynamic `/tf` chain.** `/tf_static` is now known (below), but the articulated
  links (`pelvis` ↔ `torso_link`, driven by the waist joint) come through dynamic
  `/tf` at 48 Hz and have not been walked through.
- **Kinematic odometry from joint states.** soc0 records all leg joint states at
  9 GB retention. With the URDF, leg odometry could be computed independently of
  `/aima/mc/leg_odometry` — useful both as a cross-check and as a fallback.

### Resolved

| Question | Answer | Where |
|---|---|---|
| Point cloud rate | **10.0 Hz** | bag message counts |
| LiDAR IMU rate | **200 Hz** | bag message counts |
| Per-point timestamp units | **float64 ns, relative to scan start** | [measured](#per-point-timestamp-semantics-measured-not-assumed) |
| Does leg odometry need walking? | **No** — ~167 Hz while idle | bag message counts |
| Disk space for bags | 384 GB free; **~500 MB/min** | `df` + bag size |
| Where can we write on soc1? | `/home/run` (**not** `/home/agi`) | writability test |
| Can we record vendor `aimdk_msgs` topics? | **Partly** — only the 57 types in the prebuilt tree | type table above |
| How violent is walking for the IMU? | **sd ×600, 0.26–3.02 g, no saturation** | [measured](#walking-dynamics-measured-2026-10-06) |
| Is walking data recorded automatically? | **Partly** — raw LiDAR + all IMUs yes; `leg_odometry`, `/tf`, `PointCloud2` no | `drp` configs |
| What is `lidar_raw_data`? | Raw MSOP/DIFOP byte arrays | `LidarRawData.msg` |

---

# The blocking limitation: Point-LIO has no dead-reckoning input

On `office_corridor_02`, Point-LIO drifts **14.1 m over ~31 m travelled (~45 %)**.
That is not a tuning problem, and the shape of the failure says exactly why.

**Vertical is fine, horizontal is not.** z drift at the end is **0.101 m** over four
minutes. Gravity is well observed; the failure is purely in the horizontal plane.

**It hallucinates motion when the robot is nearly still.** Distance travelled per 20 s
window, against leg odometry:

| window | leg odom | Point-LIO | ratio | median range |
|---|---|---|---|---|
| 0-20 s | 10.99 m | 10.69 m | 0.97 | 2.50 m |
| 80-100 s | 13.02 m | 13.49 m | 1.04 | 1.69 m |
| **100-120 s** | **1.83 m** | **7.66 m** | **4.19** | **1.25 m** |
| 160-180 s | 13.54 m | 26.56 m | 1.96 | 2.26 m |
| **220-240 s** | **0.03 m** | **1.62 m** | **60** | 3.37 m |

While actually walking, Point-LIO tracks distance to within a few percent. The error
concentrates in the windows where the robot **barely moved**: in the last 20 s it
moved **3 cm** and the estimator reported **1.62 m**.

**Why.** The X2 Ultra stands by actively balancing, so a "stationary" robot still
produces real footfall and oscillation on the IMU. Point-LIO propagates on that IMU.
The LiDAR should correct it — but with a 123 deg FOV at 1.25 m median range against
close corridor walls, scan matching slides freely along those surfaces and cannot.
Nothing in the filter says "you are not translating."

## What this means for the project

**LiDAR-inertial odometry alone is not sufficient on this platform.** That is not a
Point-LIO defect; it is the wrong tool for a legged robot in close quarters, used
alone.

Note what the vendor does. Their `LocalizationModule` config has:

```yaml
sub_dr_topic: /aima/mc/leg_odometry      # dead reckoning
```

Their Faster-LIO-based stack consumes **leg odometry as a dead-reckoning prior**.
Point-LIO has no such input — it is LiDAR + IMU only.

Leg odometry's strengths are exactly LIO's weaknesses here:

| | leg odometry | LiDAR-inertial |
|---|---|---|
| Stationary | **no drift** (foot contact) | drifts (IMU noise + degenerate geometry) |
| Short-term translation | good | good when geometry is rich |
| Long-term / global | drifts, no loop closure | corrects against the map |
| Degenerate geometry | **unaffected** | fails |

They are complementary. Fusing them is the architecture this robot needs, and the
vendor reached the same conclusion independently.

### Where the error actually comes from

The ratio table above is misleading on its own: ratios blow up when the denominator is
small. Measuring **displacement error per 20 s window** (magnitude, so invariant to the
yaw offset between the two frames) gives the real picture:

| window | ref | Point-LIO | error | |
|---|---|---|---|---|
| 160-180 s | 10.17 m | **18.10 m** | **+7.93 m** | fast (0.5 m/s) |
| 100-120 s | 0.50 m | 2.81 m | +2.32 m | stationary |
| 220-240 s | 0.00 m | 0.03 m | **+0.02 m** | stationary |

| source | error | share |
|---|---|---|
| stationary windows (<0.1 m/s) | 2.47 m | **17 %** |
| fast windows (>0.45 m/s) | 7.93 m | **55 %** |
| everything else | 4.05 m | 28 % |

The stationary windows are *jittery* but barely drift: in the last 20 s the estimate
wanders 1.62 m of path yet ends 0.02 m from where it started.

### The dominant failure is a discrete slip, not drift

| t | ref step | Point-LIO step | error | p90 range |
|---|---|---|---|---|
| 174 s | 1.43 m | 2.79 m | +1.36 | 3.2 m |
| **176 s** | **0.92 m** | **8.00 m** | **+7.08** | **2.8 m** |
| 178 s | 0.92 m | 5.13 m | +4.21 | 4.1 m |
| 180 s | 0.03 m | 0.05 m | +0.03 | 3.9 m |

**8 m in 2 s** — 4 m/s, against a platform maximum of 0.75 m/s. A scan-match teleport,
not accumulated drift. Point count was healthy (25.9k); what changed is that p90 range
collapsed from 6.0 m to 2.8 m, i.e. the robot was boxed in with nothing distant to
anchor against. It tracks normally again immediately afterwards, carrying a permanent
8 m offset.

### Decision: DR factor, not ZUPT

1. **ZUPT addresses 17 % of the error** — measured, not estimated.
2. **It cannot touch the dominant failure.** At t=176 the robot was walking normally;
   ZUPT never engages. Only a translation prior catches "I claim 8 m, DR says 0.92 m".
3. **ZUPT is a degenerate special case of a DR factor.** With leg odometry reporting
   zero motion, a DR constraint *is* a zero-velocity update. Build DR, get ZUPT free.
4. **Correct inside the filter, not after it.** Post-hoc fusion fixes the trajectory,
   but Point-LIO's map has already absorbed the jump. We want mapping, not just odometry.

### Measured payoff (`tools/dr_payoff.py`, 2026-10-12)

Before committing to ESKF surgery we bounded the payoff offline. The test keeps
Point-LIO's per-scan *direction* and rescales the *magnitude* to leg odometry, then
re-integrates. Only magnitudes are compared, so the unknown yaw offset between
`leg_odom` and `camera_init` never enters. It cannot correct orientation error, so it
is a **lower** bound on what an in-filter DR factor recovers.

Metric: distance from start at t=206.5 s, where leg odometry says the robot was
physically 1.84 m from where it began.

| variant | return-to-start error | recovered |
|---|---|---|
| baseline (no DR) | **14.22 m** | — |
| speed cap 1.0x v_max | 3.20 m | 77 % |
| speed cap 2.0x v_max | 5.46 m | 62 % |
| ratio gate 1.5x leg_odom | 2.10 m | 85 % |
| **ratio gate 2.0x leg_odom** | **1.56 m** | **89 %** |
| ratio gate 5.0x leg_odom | 2.51 m | 82 % |
| always (pure scale-DR) | 1.73 m | 88 % |

**The result is not threshold-sensitive.** Every variant recovers 62-89 %, and the
ratio-gate family sits in a flat basin (1.56-2.51 m) across a 3.3x range of gates.
There is no cherry-picked parameter here.

Attribution, by correcting one window at a time:

| corrected window | error | recovered |
|---|---|---|
| only 174-180 s (the slip) | 2.91 m | **80 %** |
| everything except the slip | 10.31 m | 27 % |
| only after the slip | 14.11 m | 1 % |
| everything | 1.73 m | 88 % |

**Six seconds of a 237 s run hold 80 % of the error.** This supersedes the earlier
55 % figure, which came from coarser 20 s windows.

Two things follow:

- **Total excess path is 40.6 m but position error is only 14.2 m**, because broad
  per-step inflation (Point-LIO's path is 1.33x leg odometry's) points in random
  directions and largely cancels. The slip does not cancel: ten consecutive 100 ms
  steps at 4.3-5.4 m/s, all one direction. Coherence, not magnitude, is what hurts.
- **The constraint only has to be right during the slip.** Leg odometry reported
  0.02-0.08 m per 100 ms throughout (normal walking) while Point-LIO reported
  0.43-0.54 m. The disagreement is 6-25x and unmissable by any sane gate.

Conclusion: **the DR factor is justified.** Implement it in Point-LIO's ESKF.


# The DR factor, implemented (2026-10-12)

## Verifying the assumptions first

Before writing filter code we re-checked what the plan rested on. Two of four
assumptions were wrong, and both changed the design.

| assumption | verdict |
|---|---|
| the slip is a scan-match failure, not a data gap | **holds** — 100.0 ms cloud intervals, ~25 800 pts/scan throughout, no gap |
| leg odometry is healthy during the slip | **holds** — 170 Hz, max gap 12.1 ms, 2379/2379 distinct, max 0.748 m/s vs a 0.75 m/s spec |
| the error is translation-only | **WRONG** — yaw swings +-10-18 deg per 100 ms step, 100-170 deg/s |
| it is a discrete outlier | **WRONG** — a 4.9 s contiguous runaway (t=172.6-177.5), and **30 % of all scans** exceed the platform maximum, in 229 separate episodes |

The last two killed the "gate the outlier" plan. The sweep had already said so without
our noticing: the *best gate threshold differed per dataset* (2.0x vs 1.5x) while the
no-threshold `always` variant scored near-best on both — an overfitting signature. The
right primitive is a **continuous velocity observation**, not a gate.

## Implementation

Velocity is state index 12..14 of the 30-state output filter (`state_output`:
pos 0, rot 3, offset_R 6, offset_T 9, **vel 12**, omg 15, acc 18, grav 21, bg 24, ba 27).
The residual `z = R*v_legodom - v_state` is linear in that sub-state, so H is an identity
block and the Kalman gain is a slice of P — `update_iterated_dyn_share_DR()` mirrors the
existing `update_iterated_dyn_share_IMU()` almost line for line.

`leg_odometry` is already in the `lidar_imu_chest_front` frame, the same frame as the
IMU, so **no extrinsic is needed**; only `twist` is used, never `pose`, which also keeps
the unknown `leg_odom`→`camera_init` yaw offset out of the problem entirely.

Files: `esekfom.hpp` (update + `z_DR`/`R_DR` + third model slot), `Estimator.cpp`
(`h_model_DR_output`), `laserMapping.cpp` (buffer, BEST_EFFORT subscription, call site
before the LiDAR update, bag-replay feed), `parameters.cpp`. All in
`patches/point_lio_ros2.patch`, verified to apply to a fresh upstream clone.

## Results — `office_corridor_02`

| | return-to-start | path ratio | peak speed |
|---|---|---|---|
| `dr_mode: 0` (baseline) | 13.75 m | 1.34x | **5.395 m/s** |
| **`dr_mode: 1`** | **0.79 m** | **1.00x** | **0.971 m/s** |
| `dr_mode: 2` | 29.76 m | 0.96x | — |

- **Inert when off.** `dr_mode:=0` reproduces the pre-DR baseline on 2370/2370 poses,
  max diff 0.000e+00 — the changes cannot affect upstream behaviour.
- **Deterministic.** Two `dr_mode: 1` runs: 2370/2370 bit-identical.
- Peak speed drops below the platform maximum, and the 1.34x path inflation vanishes —
  confirming the inflation was velocity-state noise, not geometry.
- On `walk_20261007_102515`, peak speed 3.762 -> 1.034 m/s, but the endpoint is
  unchanged (2.752 -> 2.771 m): that run's excursions happened to cancel instead of
  accumulating. **DR prevents divergence; it does not improve a run that never diverged.**

## Two traps worth remembering

**The offline proxy inverted the ranking.** `dr_payoff.py` scored pure scale-DR at 88 %,
and `dr_mode: 2` is exactly that, in-filter — where it measured **29.76 m, worse than no
DR at all**. Scaling along the filter's own velocity direction is a feedback loop: a
wrong direction is driven confidently at the correct speed. Post-hoc rescaling of an
already-fixed trajectory has no such term. The proxy predicted the payoff *magnitude*
well and the *design ranking* not at all.

**The `err` column is circular.** It measures distance from leg odometry's own answer, so
it rewards a passthrough. Tuning `dr_vel_cov` on it selects the degenerate solution — and
visibly does: cov 1e-4 scores best on `err` while sitting closest to leg odometry's own
1.858 m endpoint, the passthrough signature. Judge by end displacement and peak speed.

Covariance sensitivity, for the record:

| `dr_vel_cov` | 1e-4 | 1e-3 | 1e-2 | 1e-1 | 1.0 |
|---|---|---|---|---|---|
| err vs leg odom | 0.26 | 0.81 | 0.79 | 1.40 | 0.71 |
| path ratio | 0.97x | 0.98x | 1.00x | 1.03x | 1.14x |

Insensitive across four orders of magnitude. Even cov 1.0 — a sigma looser than the
platform's own top speed, so barely able to influence the solution — still takes 13.75 m
to 0.71 m. That is what distinguishes *constraining* from *dominating*.

## The honest caveat

**There is no independent ground truth in any of these numbers.** The endpoint is scored
against leg odometry, or against an assumed return-to-start. "0.79 m" means *agrees with
leg odometry to 0.79 m*, not *accurate to 0.79 m*, and leg odometry is itself a
dead-reckoning estimate that drifts. What is solid and does not depend on a reference:
the baseline produced 5.4 m/s on a 0.75 m/s platform, which is impossible, and with DR it
does not. The next recording should start and end on a physically marked spot.


# Publishing into the vendor slot

`x2_cloud_adapter/slam_publisher` relays `/aft_mapped_to_init` to all three `/slam/*`
topics. It is a separate relay rather than a Point-LIO patch so the vendor integration
is testable offline, survives an upstream bump, and keeps our patch small.

```bash
ros2 launch x2_cloud_adapter x2_point_lio.launch.py publish_slam:=true
ros2 run x2_cloud_adapter slam_publisher          # or standalone
```

**It is off by default** (`publish_slam:=false`). Everything else we have built is
read-only; this is the first component that *writes* to the robot's bus, so it is opt-in.

Verified offline end to end: replaying `results/dr_m1` relayed **2375/2375** poses to
each of the three topics with no loss.

Open, and deliberately not guessed at:

- **Frame ids.** We pass `camera_init -> aft_mapped` through unchanged. What
  `soc0_task_manager` expects is unconfirmed; `header_frame_id`/`child_frame_id`
  override it when we find out.
- **Localization vs mapping.** The vendor's stack separates pose-in-a-prior-map from
  pose-while-building. We have one estimate and no prior map, so both topics currently
  carry the same message. Revisit when relocalisation against a saved map exists.
- **`publish_tf` defaults off.** `/tf` on the robot is vendor-owned; do not contend
  with it until we know which frames are free.

# Ground truth: the marked loop-closure walk

Every accuracy number in this document is scored against leg odometry, which is itself a
drifting dead-reckoning estimate, or against an assumed return-to-start. Neither is
truth. A marked walk fixes that: if the robot starts and ends on the same spot on the
floor, true displacement between those two moments is zero, so whatever the estimator
reports is real error.

## Protocol

1. **Mark the floor.** Tape an outline of both feet, plus a heading arrow. Position is
   what matters most; the heading mark also gives a yaw check.
2. Place the robot on the mark.
3. Start recording: `./record_walk.sh -n marked_loop_01`
4. **Stand still ~10 s.** Do not skip this — the analysis needs a dwell to average over,
   and it is how the two endpoints are found automatically.
5. Walk the loop. Prefer varied geometry (office -> corridor -> back); the corridor
   alone is where scan matching degenerates, which is what we want to measure.
6. Return to the mark and align the feet and heading as precisely as you can.
7. **Stand still ~10 s.**
8. Stop (ENTER), then `./record_walk.sh --fetch`.

**Record how precisely you repositioned it** (e.g. "within ~3 cm"). That is the error
floor — a 0.05 m closure result means nothing if the robot was replaced to +-0.10 m.

## Analysis

```bash
./tools/run_point_lio_det.sh data/bags/marked_loop_01 marked_01
./tools/eval_loop_closure.py results/marked_01 data/bags/marked_loop_01
```

The dwells are detected from leg-odometry speed (`< 0.05 m/s` for `>= 3 s`), so no
timestamps need writing down. The tool reports closure drift for both Point-LIO and leg
odometry, split into xy / z / yaw, plus drift as a percentage of path length.

Validated on `office_corridor_02` before use: it correctly reports that run as **not** a
loop (both estimators put the end ~9.9 m from the start) and finds no dwell at the
beginning — exactly the gap step 4 closes.

## First ground-truth result: `marked_loop_02` (2026-10-12)

75.6 s, 755 clouds, dwells of 25.3 s and 18.6 s at the two ends, 14.1 m of path between
them. Repositioning reported by the operator: **left foot 6 cm ahead, right foot 4 cm
north-east** of their marks.

| source | closure drift | xy | z | yaw |
|---|---|---|---|---|
| Point-LIO, `dr_mode: 0` | **0.077 m** | 0.071 | -0.028 | -1.24 deg |
| Point-LIO, `dr_mode: 1` | **0.088 m** | 0.083 | -0.028 | -3.01 deg |
| leg odometry | 0.075 m | 0.075 | -0.000 | -7.73 deg |

**Point-LIO closes a 14.1 m loop to within 8 cm — 0.55 % of path.** That is the first
number in this document scored against the floor rather than against another estimator.

### What this run does *not* show

- **It does not discriminate DR from baseline.** The two differ by 1.1 cm, roughly five
  times *below* the repositioning floor. Measured reason: the baseline never diverged
  here — peak speed 1.194 m/s versus **5.395 m/s** on `office_corridor_02`. DR prevents
  divergence, so on a run with no divergence there is nothing for it to prevent. (DR
  being nominally 1.1 cm "worse" is noise, not a regression.)
- **The yaw column is not interpretable.** With a measured stance width of 0.274 m
  (pelvis->hip_pitch +-0.0713, hip_pitch->hip_roll +-0.0657), the operator's foot offsets
  imply a fore-aft differential of 0.02-0.10 m depending on the unknown direction of the
  right foot's offset — a yaw floor of **4.2 to 20.1 deg**. All three yaw figures,
  including leg odometry's -7.73 deg, sit inside that. Do **not** conclude from this run
  that leg odometry drifts in yaw.
- **The position floor is ~5 cm**, so a 0.077 m reading means true error is somewhere
  around 3-8 cm. Good enough to anchor, not sharp enough to tune against.

## DR validated against ground truth: `marked_loop_03` (2026-10-12)

82.1 s, 821 clouds, dwells of 25.2 s and 17.2 s, **24.6 m of path** between the marks --
a longer and harder loop than `marked_loop_02`.

| source | closure drift | xy | z | yaw |
|---|---|---|---|---|
| Point-LIO, `dr_mode: 0` | **1.524 m** | 1.520 | +0.103 | **+40.11 deg** |
| Point-LIO, `dr_mode: 1` | **0.142 m** | 0.139 | +0.029 | **+2.71 deg** |
| leg odometry | 0.292 m | 0.292 | -0.002 | -7.30 deg |

**The DR factor cuts real, floor-scored error from 1.524 m to 0.142 m -- a 91 %
reduction, 6.2 % of path down to 0.58 %.** Yaw error falls from 40.11 deg to 2.71 deg.

This is the first validation of the DR factor that does **not** rest on agreement with
leg odometry, and it settles the two questions `marked_loop_02` could not:

1. **DR works on real ground truth.** The 1.38 m improvement is two orders of magnitude
   above any plausible repositioning floor (centimetres), so it cannot be an artefact of
   how the robot was replaced on the mark.
2. **It is fusion, not a leg-odometry passthrough.** The fused estimate (0.142 m) is
   **2x better than leg odometry itself** (0.292 m), and its yaw (+2.71 deg) is better
   than leg odometry's (-7.30 deg). A passthrough cannot beat its own source. This is
   the ground-truth answer to a question the covariance sweep could only argue
   indirectly.

### Repositioning floor, and the floor-corrected result

Operator report: **both feet 6 cm behind the mark, no differential** (robot landed well
inside a 30x30 cm frame). A *uniform* translation does not rotate the robot, so unlike
`marked_loop_02` the **yaw floor is ~0 here and the yaw column is interpretable**.

Subtracting the known 6 cm backward displacement along each estimator's own end-dwell
heading gives the estimator's own error:

| source | raw closure | floor-corrected | yaw |
|---|---|---|---|
| Point-LIO, `dr_mode: 0` | 1.524 m | **1.560 m** | +40.11 deg |
| Point-LIO, `dr_mode: 1` | 0.142 m | **0.085 m** | +2.71 deg |
| leg odometry | 0.292 m | **0.246 m** | -7.30 deg |

**With DR, true closure error is 8.5 cm over 24.6 m -- 0.35 % of path**, and 2.9x better
than leg odometry. Audited three ways: the result is **bit-identical on re-run**
(808/808 poses), **completely insensitive to dwell detection** (identical to the
millimetre across 9 combinations of speed threshold 0.03-0.10 m/s and minimum dwell
3-10 s), and the estimator's own **wander during the end dwell is only 2.3 mm sd /
11.6 mm max**, well under the 6 cm repositioning floor. The DR-vs-baseline gap (1.38 m)
is ~20x the floor and is not in doubt; the DR-vs-leg-odometry gap (0.16 m) is ~2.7x the
floor, so it is likely but less emphatic. (The correction assumes "behind" means exactly anti-heading and that
the 6 cm estimate is good; the raw figures are reported alongside so nothing hinges on it.)

**RETRACTED: "the yaw floor is ~0, so leg odometry's -7.30 deg is real drift."** That
held only if both feet were displaced *exactly* equally. They were placed by eye, so each
foot's offset carries its own uncertainty, and it is the *differential* that sets the yaw
floor:

| per-foot uncertainty | differential | yaw floor |
|---|---|---|
| +-0.5 cm | +-1.0 cm | +-2.09 deg |
| +-1.0 cm | +-2.0 cm | +-4.17 deg |
| +-2.0 cm | +-4.0 cm | +-8.31 deg |

Eyeballing feet against tape is realistically +-1-2 cm, i.e. a yaw floor of **+-4 to
+-8 deg**. Leg odometry's -7.30 deg sits *inside* that. So it is **plausible but not
established**, and the same applies to Point-LIO's +2.71 deg -- that figure means "not
detectably wrong", not "accurate to 2.7 deg".

What does survive: **`dr_mode: 0`'s +40.11 deg is 5-10x any plausible floor and is real.**

To make yaw measurable at all, the floor has to be beaten by a longer lever arm than the
0.274 m stance. Align a straight edge ~1 m long with the robot's sagittal plane and mark
that instead: +-1 cm over 1 m is +-0.57 deg, an order of magnitude better.

Note the failure mode here is **more attitude than speed**. The baseline peaked at only
1.442 m/s -- well short of the 5.395 m/s runaway on `office_corridor_02` -- yet still
produced 40 deg of yaw error and 1.5 m of drift. DR observes velocity only, never
orientation, so the 40 -> 2.7 deg recovery is indirect: constraining velocity stops the
filter's state from wandering far enough to take attitude with it.

### Next ground-truth recording

A marked loop **through the corridor**, where the baseline is known to fail. Only there
can ground truth confirm or refute the 14.1 m -> 0.79 m DR result, which to date rests
entirely on agreement with leg odometry. To sharpen the floor, mark each foot
individually and reposition to both outlines.

# Running live on the robot

Built on soc1 at `/home/run/x2_ultra_slam` (recordings stay in `/home/run/slam_ws`).
Nothing in `/agibot/` is touched. Build takes ~2 min on the Jetson with
`COLCON_WORKERS=2` -- cap it, because soc1 also runs the LiDAR HAL. Motion control is on
**soc0**, so a heavy build here cannot affect motor timing.

```bash
rsync -az tools patches soc1:/home/run/x2_ultra_slam/
rsync -az slam_ws/src/x2_cloud_adapter soc1:/home/run/x2_ultra_slam/slam_ws/src/
ssh soc1 'cd /home/run/x2_ultra_slam && COLCON_WORKERS=2 nice -n 10 ./tools/bootstrap_slam_ws.sh'
ssh soc1 'ros2 launch x2_cloud_adapter x2_point_lio.launch.py rviz:=false publish_slam:=false'
```

## Point-LIO publishes /tf unconditionally -- gate it

Upstream calls `tf_br->sendTransform()` on every pose with no flag, broadcasting
`camera_init -> aft_mapped`. `/tf` is **vendor-owned** on this robot, so our patch adds a
`publish_tf` parameter (**default `true`**, preserving upstream behaviour exactly) and
the on-robot launch sets it **`false`**. Verified inert: 809/809 poses bit-identical.

Note `slam_publisher`'s own `publish_tf` does **not** govern this -- that flag only
affects our relay. They are two separate broadcasters.

## Stage 2 measured (2026-10-12, robot standing, damped)

| metric | result |
|---|---|
| `/aft_mapped_to_init` | **241 msgs / 24.0 s = 10.0 Hz** -- matches cloud rate exactly |
| clouds into Point-LIO (`[rx]`) | **exactly 100 per 10 s** -- no scan loss over DDS |
| `pointlio_mapping` CPU | 32.4 % of one core (~4 % of the 8-core panel) |
| `cloud_adapter` CPU | 2.8 % |
| soc1 load | 5.87 before -> 5.38 during (our load is within noise) |
| `/tf` pollution | 31 distinct frame pairs, **0** involving camera_init/aft_mapped |
| DR factor | `[dr] mode 1` confirmed active live |

**The DDS scan loss we saw earlier did not recur.** That loss came from upstream's
`SensorDataQoS` (BEST_EFFORT, depth 5); our patch subscribes deep RELIABLE
(`KeepLast(2000)`), and `[rx]` now tracks the 10 Hz cloud rate exactly.

Two `ros2 topic hz` calls returned empty during this run even though the topics were
demonstrably flowing -- the same discovery flakiness as Lesson 1/2. **Measure by
recording a bag, not by `hz`.** The numbers above come from a recorded bag.

## Stage 3 done: we published into the vendor slot (2026-10-12)

Run with the robot live, **torque off**, standing. ~45 s of publishing.

| check | result |
|---|---|
| data on `/slam/localization/odometry` | **203 msgs in 19.3 s = 10.5 Hz** (recorded) |
| `/slam/mapping/odometry`, `/slam/lidar_odom` | publisher count 0 -> 1 |
| relay | `[slam_pub] relayed 400 poses` |
| revert | publisher count back to 0, **no stray processes** |
| vendor health after | 34 nodes up, `leg_odometry` 168.5 Hz, LiDAR 10.6 Hz |

**Revert is clean and instant.** `slam_publisher` is one process; killing it removes the
DDS endpoints and the slot returns to vacant. Nothing was written to disk, no vendor
config touched, nothing in `/agibot/` modified.

### `ros2 topic info` publisher counts are NOT trustworthy

During the run, `/slam/localization/odometry` reported **`pub=0`** while simultaneously
delivering 203 recorded messages from that exact topic. `/slam/mapping/odometry` and
`/slam/lidar_odom` reported `pub=1` correctly in the same pass. Subscriber counts also
drifted (2 before, 1 during and after).

This is the same discovery unreliability as Lessons 1, 2 and 11, now shown to affect
**endpoint counts**, not just `hz` and `node info`. Treat `ros2 topic info` as a hint.
**Only recorded data proves a topic is live.**

### What this run did *not* establish

By choice, no before/during/after instrumentation was recorded, so **whether
`soc0_task_manager` reacted to our poses is still unknown**. What is established is that
publishing is mechanically sound, harmless to the vendor stack, and cleanly reversible.
The robot has a separate, paywalled localization subsystem (`/loc_tele/current_pose`,
`/loc_tele/relocalization_result`, `/heartbeat/loc_state/...LocStatusHeartBeat`); filling
the `/slam/*` slot does not activate it, and this run should not be read as doing so.

# Live walk, and the run-to-run sensitivity it exposed (2026-10-13)

`live_walk_01`: 124.5 s, 30.3 m, 1246 clouds -> **1246 live poses, zero loss over DDS**.
Live closure **0.077 m, yaw -2.22 deg**; leg odometry **1.676 m** on the same walk.

The offline replay of the *identical inputs* gave **0.812 m, +25.37 deg**. Chasing that gap
refuted four hypotheses by measurement: message ordering (stamp-sorted replay: 0.812 m
again), OpenMP non-associativity (5 runs, 1 and 8 threads: bit-identical), cloud layout
(matches the hardcoded offsets exactly), and the in-process bag reader (a DDS replay gave
1.050 m, no better). Code and config are byte-identical on robot and PC (md5).

**What explained it: the filter is highly sensitive to the replay start.** Same bag, same
code, only the first N seconds of stationary data trimmed:

| trim | DR on | DR off |
|---|---|---|
| 0 s (untrimmed) | 0.812 m / +25 deg | not run |
| 3 s | 0.065 m / -0.3 deg | 5.322 m / +59 deg |
| 6 s | 1.246 m / +47 deg | 10.894 m / -2 deg |
| 9 s | 0.083 m / +0.4 deg | 3.700 m / +57 deg |
| 12 s | 0.876 m / +63 deg | 2.710 m / +25 deg |
| 15 s | 0.921 m / +59 deg | 1.409 m / +26 deg |

DR-on closure ranges **0.065 to 1.246 m**; the live 0.077 m is one sample inside that
range. **"Live beats offline 10x" is wrong** -- there is no live/offline gap, there is a
wide distribution and live landed at its good end.

### First heading ground truth

Operator report for `live_walk_01`, measured against the 1 m edge: the robot ended
**~8 deg to the right** (right foot closer to the edge, left foot drifted away), i.e.
rotated clockwise, **about -8 deg** in ROS's CCW-positive convention. Position: ~5 cm
north-west of the mark after one corrective step back.

**CORRECTED 2026-10-13 -- the yaw figures originally here were wrong.** They came from
the ZYX yaw of each orientation, but the IMU frame on this robot sits at pitch -84..-88
deg, next to the ZYX singularity, so that "yaw" mixes in roll. Heading must be taken from
the world-frame delta rotation between the two dwells (`rel_rot()` in
`tools/eval_loop_closure.py`):

| source | old (wrong) yaw | heading, world-delta | vs operator's ~-8 deg |
|---|---|---|---|
| live Point-LIO | -2.22 deg | **+0.96 deg** | disagrees by ~9 deg |
| leg odometry | -3.77 deg | **+1.48 deg** | disagrees by ~9.5 deg |

Two largely independent estimators now agree with each other (~+1 deg) and both disagree
with the floor measurement. Unresolved. One plausible reason: the edge was judged against
the *feet*, and a humanoid's feet can sit rotated relative to its torso after a corrective
step, so foot heading need not equal body heading. The sign convention of "8 deg to the
right" is a second possible source. Not settled until a heading reference is taken off the
torso rather than the feet.

### What this changes

- **DR helps, consistently.** DR-on beat DR-off in 5 of 5 pairs, by 1.5x to 87x. The
  direction of the conclusion survives.
- **The magnitudes do not.** Every closure figure quoted earlier (`marked_loop_03`
  1.524 -> 0.142 m, "91 %", "0.35 % of path"; `marked_loop_02` 0.077 vs 0.088 m) is a
  **single sample** from a distribution this wide. Treat them as "one draw", not as the
  expected error. `marked_loop_02`'s DR-vs-baseline null result is likewise one draw.
- **The failure that remains is yaw.** The bad DR-on runs end at +47 to +63 deg. DR
  observes velocity only; nothing constrains heading, which is why velocity runaway is
  fixed but yaw still wanders.
- **Cause not proven.** The live run started SLAM ~20 s before the recorder, so its filter
  had initialised and settled before the bag begins; offline always starts cold. That fits,
  but we only measured *sensitivity to start offset*, not that pre-roll is the cause.

Also fixed: `run_point_lio.sh` played every topic, so bags containing live
`/aft_mapped_to_init` would have republished old poses into the recording. Now whitelists
the three inputs.

# The start-offset ensemble, audited (2026-10-13)

`tools/offset_sweep.py` replays a bag 11 times with 0..15 s trimmed off the start, DR on
and off, and scores every run. Before trusting it, it was independently audited (four
reviewers, every finding attacked by two skeptics: 19 raised, 13 survived both). The
findings that changed conclusions, each re-verified against the data:

1. **Every yaw number was wrong** (gimbal lock, above). The "remaining failure is yaw"
   conclusion was wrong too: the bad runs carry **8-12 deg of tilt** error (world-up has
   moved), with heading error ~10 deg alongside.
2. **Closure is bimodal.** A run either re-registers to the start map or slips; reporting a
   median/min/max band misdescribes it. Now reported as slip rate + good-mode median.
3. **Closure hid a height problem.** Closure scores endpoints only. Mid-walk height on a
   flat floor (`dz`, see below) is *worse* with DR on in 8/11 runs on both hard loops.
4. **Crashes were invisible.** The harness exited with the status of its last pipeline,
   not the node's. Now it exits with the node's status, and the sweep rejects any run that
   did not feed every cloud -- which immediately caught **4 segfaults, all DR off**, on the
   corridor. Before, they would have been scored on truncated trajectories.
5. **Metrics that are not error measures were being tallied.** Peak speed (real chest motion
   reaches ~0.84 m/s) and leg-odometry agreement (anti-correlated with truth on loops) are
   now descriptive only.

## The harness was not deterministic under load -- now it is

Three identical replays run concurrently produced **two different trajectories** (diverging
86 s in, 3.6 cm max, 5 mm in closure). Cause: ikd-Tree rebuilds subtrees of >= 1500 points
on a **background thread**, so map contents at query time depended on CPU scheduling. Every
earlier "bit-identical" check had run on an idle machine. Fixed in the patch: in replay mode
the threshold is set to INT_MAX so every rebuild is synchronous (live keeps upstream's 1500
-- large rebuilds must not stall the filter). Second impurity: the recorder dropped a
variable 0.3-2.2 s of leading poses (it must discover the publisher; the topic is
VOLATILE). Fixed: replay now waits for its subscriber before feeding. Verified: **six
concurrent replays, identical pose counts, identical closure to every digit, zero differing
poses across 15 pairwise comparisons.**

The thread noise never flipped a run between modes (max 5 mm across 66 pairs), so the
start-offset sensitivity is real, ~250x larger than the noise.

## What the ensemble says about DR (11 offsets x 5 bags, deterministic build)

| bag | slips DR on / off | good-mode closure on / off | mid-walk dz mean on / off | DR-off peak speed |
|---|---|---|---|---|
| `live_walk_01` | **5/11 vs 10/11** | 0.077 / 0.072 m | 0.212 / 0.148 m | 3.5 m/s |
| `marked_loop_03` | **0/11 vs 7/11** | 0.131 / 0.132 m | 0.144 / 0.096 m | 2.6 m/s |
| `marked_loop_02` | 0/11 vs 0/11 | 0.088 / 0.080 m | 0.030 / 0.048 m | 1.2 m/s |
| `office_corridor_02` | -- (no truth) | -- | 0.747 / **100.8 m** | **735 m/s** |
| `walk_20261007_102515` | -- (no truth) | -- | 0.029 / 0.070 m | 11.0 m/s |

DR-on peak speed is 0.87-1.04 m/s on every bag. Re-running all 66 loop-bag runs on the
deterministic build changed no run's mode (max closure change 21.8 mm), so the threaded-build
numbers quoted earlier stand.

**Corrected: the corridor "crashes" were not a DR-off property.** On the threaded build, 4/11
DR-off corridor runs segfaulted; on the deterministic build all 11 complete. The segfaults
came from ikd-Tree's background rebuild thread acting on a filter that had diverged to
kilometre-scale coordinates. **This is a live risk**: the robot runs the threaded build
(rebuilds must not stall the filter), so a diverging filter there can crash the node. DR
prevents the divergence, which is what protects against it -- but the claim "DR prevents
crashes" named the wrong mechanism.

**DR is a robustness fix, not an accuracy fix.** When neither mode slips, closure is the same
(0.077 vs 0.072, 0.131 vs 0.132, 0.088 vs 0.080 m). What DR changes is how often things go
wrong: slips, divergence (corridor peak speed 1.0 vs 649 m/s) and crashes. Earlier claims of
"91 % better" compared a slipped baseline draw with an unslipped DR draw.

**And it costs height on hard walks.** On both hard loops DR-on holds height worse mid-walk
(8/11 each); on the two easy walks it holds it better (10/11, 11/11).

## Why DR costs height: hypothesis, NOT confirmed

Hypothesis: the residual is `R * v_legodom - v_state`. It depends on the attitude `R`, but the
update puts the Jacobian only on the velocity block -- it treats `R * v_legodom` as a fixed
measurement. With a tilt error, walking velocity would project into false vertical velocity
that the filter integrates, and nothing would let DR correct the tilt.

**The observational evidence does not separate it.** `tools/dr_vertical_check.py` on
`live_walk_01` (deterministic build, 6 offsets each):

| | corr(filter v_z, (R_est * v_leg)_z) | integral of that term over the walk |
|---|---|---|
| DR on | +0.78 .. +0.90 | -0.49 .. -1.22 m |
| DR off | +0.60 .. +0.77 | -0.57 .. -1.35 m |

The DR-off control shows nearly the same signature, so the +0.81 correlation first cited as
evidence is not specific to DR: gait bob is present in both v_z and leg odometry's body
velocity, and any tilt error scales both together. That claim was made before running the
control and was over-read. The height cost of DR on hard walks is measured (8/11 worse on
both hard loops); its cause is **unexplained**. Settle it by intervention, not correlation:

Candidate fixes, to be judged by a full ensemble, not one run: (a) put the attitude
Jacobian `-[R v]x` into the DR update so DR can correct tilt; (b) apply DR to horizontal
velocity only, never pushing v_z.

# Intervention: why does DR cost height? (2026-10-13)

Two experimental DR modes, alongside the unchanged baselines (0 = off, 1 = current DR):

| mode | residual | what it tests |
|---|---|---|
| 3 | mode 1 without its direct world-z row | is the height cost carried by DR's z row? |
| 4 | body frame `v_leg - R^T v`, **with** attitude Jacobian `H_rot = [R^T v]x`, `H_vel = R^T` | is the height cost the missing attitude Jacobian? |

Caveat on mode 3 (from review): the x/y rows still move v_z, pos_z and attitude through the
filter's cross-covariances, so mode 3 removes only DR's *direct* vertical channel. A null
result under mode 3 would not clear the z channel.

Verified before spending the compute:
- **Mode 4's Jacobian** was derived independently twice from the code's own conventions
  (IKFoM right perturbation `R <- R Exp(dtheta)`, residual `z = y - h(x)`, `H = dh/ddx`,
  rot at tangent cols 3..5, vel at 12..14) and checked by central finite differences:
  error 1e-8 with clean second-order convergence; the sign-flipped Jacobian fails (so the
  test has power). One filter step shrinks the residual 290x with the code's sign.
- **Modes 0 and 1 are bit-identical** on the new build (pose counts and every pose), so the
  existing deterministic sweep is a valid baseline and only modes 3/4 needed running.
- **Guards**: an unsupported `dr_mode` now exits with an error (it used to log "[dr] mode N"
  and silently do nothing); the node logs `[dr] updates applied: N`, and the sweep rejects
  any DR-on run that applied none.

Risks to watch in mode 4 (review, not bugs): its Jacobian lets a leg-odometry direction
bias or slip rotate attitude, including yaw, at full gain; there is no innovation gate;
and if leg odometry reports pelvis velocity rather than chest-IMU velocity, the missing
`omega x r` lever-arm term would be absorbed into attitude.

## Result: neither intervention removes the height cost

Ensemble, 5 bags x 11 start offsets, modes 3 and 4 against the unchanged baselines
(`tools/sweep_report.py`, merged files):

| bag | median mid-walk dz: off / DR1 / DR3 / DR4 | slips: off / DR1 / DR3 / DR4 |
|---|---|---|
| `live_walk_01` | 0.148 / 0.212 / 0.284 / 0.189 m | 10 / 5 / 7 / 5 of 11 |
| `marked_loop_03` | 0.096 / 0.144 / 0.152 / 0.140 m | 7 / 0 / 0 / 0 of 11 |
| `marked_loop_02` | 0.048 / 0.030 / 0.053 / 0.033 m | 0 / 0 / 0 / 0 of 11 |
| `walk_20261007_102515` | 0.070 / 0.029 / 0.045 / 0.033 m | (no truth) |
| `office_corridor_02` | 100.8 / 0.747 / 1.088 / 0.995 m | (no truth) |

- **Mode 3 is worse.** Median dz is higher than DR1 on 5/5 bags; better in only 16/55 paired
  runs. It also weakens robustness (7/11 slips on `live_walk_01`; peak speed up to 2.8 m/s).
  DR's direct vertical row was *helping* height, not causing the cost.
- **Mode 4 is indistinguishable from DR1.** Better on dz in 26/55 paired runs, lower median dz
  on 2/5 bags, identical slip rates, marginally lower tilt (0.42 vs 0.78 deg, 0.45 vs 0.50 deg
  on the hard loops). The added complexity and its yaw-coupling risk buy nothing measurable.
- **Conclusion: the missing-attitude-Jacobian hypothesis is not supported.** Mode 1 stays the
  default; modes 3 and 4 stay in the code as documented negative results.

### Route check: level (operator, 2026-10-14)

All routes are level; the only relief is a door threshold of at most 3 cm, and the floor
looks flat (a global tilt of the whole floor cannot be ruled out by eye, but would not
produce 10-15 cm of mid-walk height change on a loop that returns to its start). So `dz`
above a few centimetres **is filter error**, for DR on and off alike. The height drift is
real and unexplained; it is parked, not dismissed (see "Scope decision" below).

### (Original note) Assumption not yet checked: is the route level?

`dz` treats any height change while walking as error, which is only true on a level route.
DR *off* also shows 0.10-0.15 m mean and ~0.4-0.5 m peak dz on the hard loops, which is a lot
of error for a chest that should bob a few centimetres. Leg odometry cannot arbitrate: its
z is identically ~0 (it does not model height). If the hard loops include a ramp, threshold
or sloped section, part of "the height cost" is real terrain and the metric is wrong there.

# The locomotion command path (2026-10-14, reconnaissance; no motion yet)

Navigation is worthless if the robot cannot follow a velocity command, and that is the
least-proven link. Findings, all read-only:

- **Topic** `/aima/mc/locomotion/velocity`, type `aimdk_msgs/msg/McLocomotionVelocity`:
  header, `source` (string), `forward_velocity` m/s (+fwd), `lateral_velocity` m/s (+left),
  `angular_velocity` (+left). The vendor comment says "m/s" for angular; recorded data shows
  **rad/s** (commanded -1.000 -> measured -1.066 rad/s yaw rate).
- **Consumer**: `mc_ros2_node` subscribes BEST_EFFORT/VOLATILE; the other subscribers are
  the three drp recorders. **Producers**: `soc0_rc` (remote), `soc2_interaction_slave`,
  `app_proxy`. The motion controller arbitrates between sources.
- **The remote streams continuously at ~49 Hz while connected, zeros included** (6094
  messages, 2667 non-zero, all `source: 'rc'`, on `live_walk_01`); absent when the robot was
  passive. A second publisher will be interleaved with those zeros -- the test reveals how
  mc arbitrates.
- **Tracking** on three recorded walks: commanded 0.80 m/s -> 0.68-0.81 m/s measured; commands
  up to 1.8 are clipped near 0.8 m/s. corr(command, motion) +0.35..+0.75 at 1 s sampling.
  `tools/decode_locomotion_cmd.py` decodes the topic from any bag (manual CDR; the aimdk
  type support is aarch64-only). Note: leg odometry's body x is NOT robot-forward (IMU frame
  pitched ~-85 deg); use world-frame motion.
- **Motion modes** (`McAction`): 2 SOFT_EMERGENCY_STOP, 3 DAMPING, 4 ZERO_TORQUE,
  1 PASSIVE, 200 STAND, **300 LOCOMOTION_DEFAULT**, 301 RUN, 302 LOCOMOTION_STEP, ...
  Set by the remote via `SetMcAction`; queried with `GetMcAction`
  (`/aimdk_5Fmsgs/srv/GetMcAction`). **The response's numeric `current_action` reads 0
  while `action_desc` is set** (`'PASSIVE_DEFAULT'`), so gate on the description.
- Type support for calling it: the vendor's `/agibot/software/common` install (python +
  C libs), used read-only via PYTHONPATH/LD_LIBRARY_PATH/AMENT_PREFIX_PATH.

`tools/loco_cmd_test.py` is the first-motion test. Its refusal path was exercised in passive
mode before any motion: it first *did* send 42 zero commands despite refusing and crashed on
exit -- both fixed; it now exits 3 with nothing published.

Dry run 1 (2026-10-14, robot standing): mode `STAND_DEFAULT status=100`, so the interlock
(then requiring `LOCOMOTION_DEFAULT`) refused -- 0 messages published. That interlock was
wrong for this robot, as mc's own logs showed:

## How mc arbitrates motion commands (mc's log + config on soc0, read-only, 2026-10-14)

- **There is no walk-mode toggle.** The PS5 controller just sends velocities. mc switches
  *itself*: on an accepted motion command from a standing robot it logs `Current state is
  stable, will auto set moving action: LOCOMOTION_DEFAULT`, and ~3.6 s after the command
  ends `...is moving, will auto set stable action: STAND_DEFAULT` (11:07:28 -> 11:07:31.7).
- **Registered input sources**, from `/agibot/software/mc_param/robot/lx2501_3_t2d5/mc.yaml`
  `input_sources` and the startup log: **rc 80, vr 70, app_proxy 60, interaction 50,
  pnc 40**, every one with `timeout: 1000` ms. The active one is readable with
  `GetCurrentInputSource` (it reports `rc`, 80, 1000 ms).
- **Unregistered sources are dropped.** Our first tool tagged its messages `x2slam_test`;
  mc logged `Input Source is not enabled, will drop this input directly!!! source:
  x2slam_test` for each one (49 lines, 10:51:23). Those messages never reached the controller.
- **`pnc` (planning-and-control) is the vendor's slot for navigation.** Its priority is
  *below* the remote's, so the operator's stick wins.
- **mc has its own command watchdog.** Each source's command expires after its timeout
  (`cmd: ...LocomotionVelocity has been expired, clear command ...`, 3829 occurrences in
  the logs). This is not yet verified for our source; the live test checks it with leg
  odometry.
- **Speed bounds** (`GetMcLocomotionSpeedStatus`): current mode LOW, forward -1.0..0.8 m/s,
  lateral and angular +-1.0. This explains the clip near 0.8 m/s seen in the recorded walks.
  MEDIUM 1.2, HIGH 1.8.
- `McActionStatus`: 0 IDLE, 100 RUNNING, 200 TRANSITION.

`tools/loco_cmd_test.py` was changed to match:
- It publishes as `pnc`.
- The start interlock accepts `STAND_DEFAULT` or `LOCOMOTION_DEFAULT` with status RUNNING.
- While commanding it also accepts TRANSITION, and aborts on any other mode.
- It logs the current input source before, during and after.

**Dry run 2** (11:16:50, standing, zeros only, as `pnc`):
- 141 zeros sent, interleaved with 401 `rc` zeros.
- mc logged **no drop line for `pnc`**: the source is enabled and accepted.
- No mode change (STAND_DEFAULT throughout); the current source stayed `rc`.
- Net displacement 0.001 m.
- Still open, and answered only by the live test: does a non-zero `pnc` command take
  effect while the remote streams zeros at higher priority?

**Live test 1** (11:26:08, 0.10 m/s for 2 s, as `pnc`; soc0 and soc1 are PTP-aligned):

| time | event |
|---|---|
| 09.861 | soc2 interaction agent: `HeadTouchEvent` -> "touch_head" TTS + preset animation `3038` (area 11) sent to mc |
| 10.332 | our first non-zero command; mc logs `Set new input: source: pnc` in the same ms |
| 10.507 | mc: `will auto set moving action: LOCOMOTION_DEFAULT` -- then `Cannot exit HeadOnlyController when motion status is not IDLE` x118 |
| 12.300 | our last non-zero command; zeros until 13.308 |
| 13.08 | transition completes: LOCOMOTION_DEFAULT RUNNING (2.6 s late) |
| 13.71 / 15.35 | mc auto-sets STAND_DEFAULT / STAND_DEFAULT RUNNING |

What it showed:
- **Arbitration works.** A non-zero `pnc` command takes over from the remote's
  higher-priority zero stream, immediately. `GetCurrentInputSource` reported `pnc`
  mid-command.
- **Our command triggers mc's own stand -> walk switch.**
- **Stop is clean.** The 3 cm of leg-odometry motion is the gait engaging and disengaging
  after the window.
- **No forward walking:** the transition outlasted the 2 s window.
- **The interaction agent on soc2 can block locomotion start for seconds.** A head-touch
  animation did here. It also requests animations around person detection (a call at
  11:24:48 followed "Users change: 1 persons"; causation inferred, not proven).
- **Implication for navigation:** a follower must tolerate a variable start latency, and
  must not treat "commanded but not moving" as a fault too early.

Tool change: the command is published while waiting (<= `--max-start-wait`, 3 s cap) for
`LOCOMOTION_DEFAULT` RUNNING. The `--duration` window starts only then, so walking time is
still <= duration; with no switch it sends zeros and aborts. Exercised offline against
simulated mode sequences: normal, never switches, e-stop during the wait, e-stop while
walking, dry run. Every path ends on zeros.

**Live test 2** (11:33:11, 0.10 m/s, 2 s window, hands off the head; operator also saw
live test 1 switch stand -> walk):
- **Start was fast.** mc was walking (`LOCOMOTION_DEFAULT` RUNNING) **0.23 s** after our
  first command and stayed RUNNING for the whole window. Non-zero commands ran 2.20 s
  (0.23 s start + 2.0 s window), then 1 s of zeros.
- **Arbitration held.** `pnc` was the current source throughout (101 non-zero `pnc`
  commands against 411 `rc` zeros).
- **Motion, from leg odometry:**
  - The robot progressed ~7 cm along its net direction during the window, with ~+-3 cm of
    gait sway superimposed.
  - Speed in the 2nd half of the window was **0.052 m/s against 0.10 commanded**.
  - Net displacement after settling: **4.7 cm** (expected ~20 cm at full tracking).
- **Stopped.** 0.009 m/s at 2-4 s after the zeros. mc returned to stand by itself about
  3 s after the zeros: height -1.7 cm while walking, back to 0 at 18.9 s.
- **Operator observation:** **one step forward, ~5-8 cm, no noticeable orientation
  change.** The step itself was at normal walking pace, since a leg cannot be swung
  slowly without losing balance, and forward progress matched a slow command. So the sign
  is right (forward is forward) and the magnitude agrees with leg odometry (4.7 cm net,
  ~7 cm peak). The direction rests on this observation; the CSV logs position only.
- **Tracking at 0.10 m/s is not characterised.** One step in a 2 s window is too little to
  measure. Recorded remote walks tracked 0.68-0.81 m/s at 0.8 commanded. Measure this when
  the waypoint follower exists, with heading and body velocity logged.

**Command path: done for now.** A registered source (`pnc`) is accepted over the remote's
zero stream. mc starts and stops walking itself, expires stale commands after 1 s, and
the operator's stick outranks us. The navigation layer has what it needs.

## Steering facts for the waypoint follower (2026-10-15, recorded walks only, no motion)

Checked before designing the follower, from the remote's commands and leg odometry on four
walks (`tools/cmd_tracking.py`) and the live map pose of `loc_walk_01` (`tools/heading_check.py`).

- **`angular_velocity > 0` turns the robot counter-clockwise (left) in the map.**
  - corr(command, leg-odometry yaw rate) is **+0.92 to +0.97** at 0-0.25 s lag, on
    loc_walk_01, map_walk_01, test_walk_01 and live_walk_01.
  - Leg odometry's world frame and the map frame agree on the sign of every turn: 24/24
    two-second chunks, corr +0.995, median difference 1.5 deg.
  - The map frame is z-up: `closure_in_robot_frame.py` put the loc_walk_01 end 5.3 cm
    *right*, and the operator saw ~5 cm right. A flipped z would have said left.
- **Command -> motion lag is ~0.25-0.5 s.** Turn rate correlates best at 0-0.25 s, speed at
  0.5 s (1.0 s on live_walk_01).
- **Speed follows the command roughly 1:1 up to 0.6 m/s** on map_walk_01, the largest sample
  (1 s bins: 0.02-0.1 -> 0.085, 0.1-0.2 -> 0.16, 0.2-0.3 -> 0.26, 0.3-0.45 -> 0.37,
  0.45-0.6 -> 0.48 m/s). The other walks scatter more, because the stick is almost never
  held steady and a window that straddles a deceleration pairs a low mean command with fast
  motion. **Tracking at a steady 0.1-0.2 m/s is still unmeasured.** The follower's own logs
  will measure it.
  - Correction: `decode_locomotion_cmd.py`'s "max cmd fwd" is the max over its 1 s
    *samples*, not over all messages. On loc_walk_01 it said 0.404 against 0.592 m/s achieved;
    the full stream peaks at 0.707.
- **The robot's heading comes from the map pose:** `R_map_body * f_body`, projected
  horizontal. `f_body` (robot-forward in the IMU frame, from leg-odometry walking velocity)
  is about `-z_body` on every walk, but its heading component varies between walks:
  -4.1 (map_walk_01), -3.6, -1.5, +0.2, +0.8, +0.8 deg. On loc_walk_01's straight spans,
  pose heading minus travel direction is median -0.5 deg with map_walk_01's `f_body` and
  +3.8 deg with its own. **Robot heading is known to about +-3 deg.** A follower that
  re-aims at the waypoint every cycle turns that into a slight curve, not an arrival error.

# Mapping and relocalisation with FASTLIO2_ROS2 `pgo` + `localizer` (2026-10-14, source read only)

Plan: freeze our odometry (Point-LIO + DR mode 1) and use only two downstream nodes from
`FASTLIO2_ROS2-main/` (gitignored): `pgo` (loop closure, map save) and `localizer` (ICP
against a saved map). An external review proposed this; its claims were checked against
the source, and the load-bearing ones by hand. **Nothing has been built or run yet.**

**Their `fastlio2` cannot replace ours (the review was right):**
- Its only input is a `livox_ros_driver2/CustomMsg` (`lio_node.cpp:54`); it has no
  PointCloud2 path.
- It multiplies acceleration by **10.0** (`lio_node.cpp:125`, Livox g units) and fixes
  the gravity magnitude at 9.81. Our m/s² IMU would read ~98 m/s² at rest, so it would
  diverge at once while initialisation still passes silently.
- It has no leg-odometry input. It is also **not** upstream FAST-LIO2: it is a
  re-implementation with its own 21-dof IESKF, and `ieskf_max_iter` is read but never applied.

**What pgo and localizer require.** Neither node checks frame-id strings, only geometry.
- **Inputs:** `PointCloud2` + `nav_msgs/Odometry`, ApproximateTime-synced. Only
  `pose.pose` is used. All topic names come from YAML and every key is mandatory.
- **The cloud must be in the odometry's child (IMU) frame, deskewed to the odometry stamp.**
- **Output is TF `map -> camera_init` only**, unconditional, with no switch, and no pose
  topic. The localizer re-sends it every 10 ms. On the robot `/tf` is vendor-owned, so
  both nodes must be remapped there, and a map-frame pose for `/slam/localization/odometry`
  has to be composed by us (`map->camera_init` x odometry). Never run both nodes together:
  they broadcast the same edge.
- **Wall-clock timers:** pgo keeps one pair per 50 ms tick and discards the rest of its
  queue (`pgo_node.cpp:193-203`); the localizer runs ICP at 1 Hz on the newest scan. DDS
  playback is therefore non-deterministic. `SimplePGO` and `ICPLocalizer` are ROS-free
  classes, so a bag-driven offline driver can make it bit-identical.

**Point-LIO's `/cloud_registered_body` does not meet that contract.**
- It is the **raw** scan with only the static extrinsic applied. `IMU_Processing.hpp:130`
  copies `meas.lidar` into the "undistorted" cloud, because Point-LIO updates point by
  point and never deskews.
- It is disabled in our config anyway (`scan_bodyframe_pub_en: false`).
- `/cloud_registered` *is* deskewed: each point is mapped with the state at its own time
  (`laserMapping.cpp:1229-1233`). But it is voxel-downsampled at 0.25 m.
- Back-projecting `/cloud_registered` with the same-stamp odometry, `p_b = Rᵀ(p_w - t)`,
  gives a deskewed body-frame scan at scan end.
- The stamps are bit-identical (`lidar_end_time`) as long as
  `publish_odometry_without_downsample` stays false.

**Traps found in their code and config:**
- **Loop time window.** The default `loop_time_tresh: 60` s rules out any loop on
  `marked_loop_02`, which returns ~57 s after the first key pose. Set it to ~20.
- **pgo cannot rescue a slip.** `loop_search_radius: 1.0` m, so a run whose closure is
  off by more than 1 m gets no loop candidate. It only refines good runs; DR's
  slip-rate gain still matters.
- **Odometry noise assumes z-up.** The edge noise is rotation 1e-6 and translation
  (1e-4, 1e-4, 1e-6) in the key pose's *body* frame (`simple_pgo.cpp:54`). Our body z
  is near-horizontal (IMU pitched ~-85 deg), so the stiffest translation axis is a
  walking direction, not height. This must be re-expressed for our frame.
- **`relocalize` initial pose.** The service takes the **map->body (IMU)** pose, composed
  yaw*roll*pitch, not map->camera_init. An all-zero request therefore starts ICP ~86 deg
  off. A "relocalize success" reply only means the PCD loaded; ICP success comes from
  `relocalize_check`.
- **Loose ICP gates.**
  - Loop closure accepts fitness <= 0.15 m² (~0.39 m RMS).
  - The localizer sets no maximum correspondence distance.
  - The loop variance equals the fitness score, with no robust kernel.
  - A scan slid along a corridor can pass. Unmeasured.
- **Forward-only 123 deg FOV.** Loops and relocalisation can only succeed on revisits
  with a similar heading.

**Build:**
- GTSAM is not installed (`ros-humble-gtsam` 4.2.0 is available). pgo needs it; the
  localizer does not.
- Build only `interface pgo localizer`, outside `slam_ws/src`. Their `fastlio2` needs the
  Livox driver and Sophus, and `bootstrap_slam_ws.sh` builds everything in `slam_ws/src`.
- Their launch files also start their fastlio2 and rviz, so use `ros2 run`.

**Data:**
- No existing result bag contains a cloud; the harness records only `/aft_mapped_to_init`.
  This is a re-run from the `_plio` inputs, not a re-recording.
- Replay runs ~16x real time (1292 poses in 8.0 s). Recording 1 MB clouds at that rate
  needs a deep recorder queue and a check that the cloud count equals the pose count.
- **`marked_loop_02`, `marked_loop_03` and `live_walk_01` each started on a different taped
  mark** (operator, 2026-10-14). So none of them can serve as a relocalisation test against
  another's map. A relocalisation test needs a new walk that starts on the mark of the
  walk the map was built from.

**Mapping step 1 done (2026-10-14): clouds out of the deterministic harness.**
- **Cloud recording.** `RECORD_CLOUDS=1 ./tools/run_point_lio_det.sh <bag> <out>` also
  records `/cloud_registered`, with a deep RELIABLE recorder queue
  (`tools/record_qos.yaml`). The run fails (exit 6) unless the cloud count equals the pose
  count. The flag is off by default.
- **Per-point deskew, verified in source.** Each point of `/cloud_registered` is mapped
  with the state at its own timestamp: `h_model_output` (`Estimator.cpp:277-279`) for every
  point, then again after a successful update (`laserMapping.cpp:1229-1233`). The cloud is
  resized every scan (`:1049`). Odometry and cloud are published once each per scan with
  the same stamp (`:1396`, `:1409`).
- **`marked_loop_03` (DR mode 1):** 821 clouds fed, 817 poses and **817 clouds**
  recorded, 50 MB. The trajectory is **bit-identical** to a run without cloud recording,
  so recording does not perturb the filter.
- **Closure of this run:** 0.142 m (0.58 % of 24.6 m), heading +7.05 deg. Leg odometry
  gives +7.47 deg, so the robot likely did end ~7 deg rotated, within the 4-20 deg
  repositioning floor. pgo has little to correct here: 14 cm against a ~6 cm repositioning
  floor.

**Mapping step 2 done (2026-10-14): pgo offline, deterministic.**
- **Workspace.** `tools/bootstrap_nav_ws.sh` builds `nav_ws/` (gitignored):
  - FASTLIO2_ROS2's `interface`, `pgo` and `localizer`, copied from the pristine
    `FASTLIO2_ROS2-main/`, plus `patches/fastlio2_ros2.patch`;
  - our `nav_src/x2_nav`.
  It is kept out of slam_ws because slam_ws is also built on the robot, and pgo needs
  GTSAM (`ros-humble-gtsam` 4.2.0, installed on the laptop 2026-10-14).
- **The patch (3 changes):**
  - initialise pgo_node's `last_message_time`;
  - **isotropic odometry translation noise** (1e-4 on all axes). Upstream's
    (1e-4, 1e-4, 1e-6) assumes body z is up, and ours is near-horizontal; isotropic is the
    only choice that does not depend on which body axis points up;
  - a `cachePairs()` accessor, so loops and their ICP scores can be logged.
- **`x2_nav/pgo_offline <result_bag> <config> <out_dir>`** replaces pgo_node + bag play.
  - **Why.** pgo_node's 50 ms wall timer keeps the front of its queue and drops the rest,
    so results depend on pacing.
  - **What it does.** It feeds every scan, in stamp order, through the same SimplePGO calls
    as pgo_node's timerCB. Each `/cloud_registered` scan is first back-projected into the
    body frame with its same-stamp pose, `p_b = Rᵀ(p_w - t)`.
  - **Outputs.** `map.pcd`, `keyposes.txt` and `loops.txt`, plus two map-frame trajectory
    bags (`online` = causal, as pgo_node's TF would give it; `final` = after the last
    optimisation). Both read with the existing eval tools unchanged.
  - **Config:** `nav_src/x2_nav/config/pgo_x2.yaml`. `loop_time_tresh` is 20 s (was 60).
- **Back-projection check.** The mean viewing direction of the body-frame scans is the
  same at scans 50, 400 and 700 (~[0.3, 0, -0.95], i.e. LiDAR-forward). A wrong transform
  would rotate it with the robot's heading. Median ranges are 2.9-4.0 m; ~1250 points per
  scan (0.25 m voxels).
- **`marked_loop_03` result:**
  - 817 frames, 63 key poses, **1 loop**: key 62 (57.7 s) -> key 0, ICP fitness 0.046 m².
  - Final map<-odom correction **5.1 cm, 0.06 deg**. Map: 82,701 points.
  - **Bit-identical across two runs** (keyposes.txt and map.pcd). Runs in 0.3 s.
- **Closure (first vs last dwell):**

  | source | closure | z | heading |
  |---|---|---|---|
  | Point-LIO + DR | 0.142 m | +0.029 m | +7.05 deg |
  | pgo `final` | **0.117 m** | -0.016 m | +7.09 deg |
  | repositioning floor | ~0.06 m | | 4-20 deg |

  **Do not read this as "pgo improves accuracy by 2.5 cm".** The loop constraint is an
  ICP measurement between the end and start scans, so the post-pgo closure partly
  measures pgo agreeing with its own constraint. ICP, Point-LIO and leg odometry all keep
  the ~7 deg end heading, which suggests the robot really did end ~7 deg rotated. Both
  closures are about 2x the repositioning floor. What this run shows: the loop is
  *found*, the correction is small and sane, and the map is deterministic. Accuracy
  needs an independent test (relocalising a *different* walk).

**Mapping step 3 (2026-10-14): offline relocalisation. Works, with one required fix and one open failure.**

`x2_nav/localizer_offline <map.pcd> <result_bag> <config> <out> (--init x,y,z,yaw | --search)`
- **Tracking** uses FASTLIO2_ROS2's own `ICPLocalizer` (two stages, their thresholds) at the
  node's 1 Hz cadence: offset = T_map<-odom, guess = offset * T_odom.
- **`--init`** takes **T_map<-camera_init**, not upstream's T_map<-body. With our body
  frame pitched ~-85 deg, upstream's convention would start ICP ~86 deg off.
- **`--search`** grid-searches (x, y, yaw) seeds, registering the walk's first 3 m (in its
  own camera_init) against the map. It ranks distinct refined solutions by inlier ratio.
- **Output:** a map-frame trajectory bag, readable by the existing eval tools.
  Deterministic. `tools/compare_traj.py` scores one trajectory against another by stamp.

**Known-shift self-test.** `marked_loop_03` is localised against its own map moved by
(3, -2, 0 m, 70 deg). Same data, so this is an optimistic test of the machinery, not of
accuracy.
- The search recovers the shift to 1 cm / 0.2 deg.
- **Upstream 6-DOF ICP failed it:** in the last 25 s it settled on a solution **tilted
  3.7 deg and 14 cm high** (closure tilt 3.68 deg against odometry's 0.76 deg, level floor).
  It still passed the fitness gates easily (refine 0.005 m² against a 0.1 gate).
- **Fix (in the patch):** `yaw_estimation.h`, a closed-form 4-DOF (x, y, z, yaw)
  point-to-point estimator plugged into both ICP stages (`yaw_only: true`). It is
  justified because the map and camera_init are both gravity-aligned and odometry tilt
  drift is < 1 deg.
- **Errors after the fix** (p95, vs the shifted pgo trajectory): horizontal 0.114 ->
  **0.082 m**, vertical 0.165 -> **0.044 m**, rotation 3.07 -> **0.61 deg**. Runner-up
  margin 97 % vs 75 % inliers.

**Cross-walk** (different walks, same office, different tape marks; map = `marked_loop_03`
pgo map). The truth available is each walk's own return to its mark:

| walk | odometry-only closure | via the map | fit to the map |
|---|---|---|---|
| `live_walk_01` (offset-0 replay is a SLIPPED draw: tilt 9 deg, z +0.6 m) | 0.540 m horiz, +11.95 deg | **0.112 m, +2.30 deg** | 0.013 m², 125/125 accepted |
| `marked_loop_02` | 0.083 m, +6.29 deg | **0.159 m, +12.27 deg (worse)** | 0.054 m² (RMS 0.23 m), 66/76, failures at 35-40 s |

- **`live_walk_01`: credible.**
  - Tracking ends at the *identical* offset (x -1.669, y -0.569, yaw -10.16 deg) from two
    different initial guesses (3 m search, and whole-walk search).
  - The offset's ~10 deg yaw change over the walk matches the odometry's heading drift
    (+11.95 deg).
  - The localizer corrects the horizontal and heading drift of a bad odometry draw. It
    cannot fix tilt or z, by design (4-DOF).
- **`marked_loop_02`: not reliably localisable on this map.**
  - The 3 m search is a coin flip: 59.2 % (yaw 17 deg, z 0) vs 59.1 % (yaw -85 deg,
    **z +0.52 m**).
  - The whole-walk search picks the second, but a 0.5 m height offset is physically
    impossible on one level floor. Neither hypothesis fits well.
  - Suspected cause, NOT verified: map coverage. The E1R sees only 123 deg forward, so a
    loop walked in a different direction sees different walls. The map holds only the
    surfaces `marked_loop_03` faced.

**What this means for navigation:**
- The localizer can hold a pose against a map and correct odometry drift (`live_walk_01`).
- **The map must be recorded so that it covers the directions the robot will travel.**
  Single-direction loops are not enough with a forward-only LiDAR.
- A height prior (same floor => z offset ~ 0) would have rejected the implausible
  hypothesis. Not implemented yet.

**Mapping step 4 (2026-10-14): first map + test walk with ground truth** (`RUNBOOK_mapping_walk.md`).

`map_walk_01`: 268 s, 66.7 m. Loop, 180 deg turn on the home mark, the same loop reversed,
180 deg back. Operator: ended **one X2 foot-width to the right**, heading on the edge.
`test_walk_01`: 140 s, 28.3 m, irregular moves in part of the map. Operator: ended **9 cm
behind** the starting pose, heading unchanged.

- **Point-LIO's closure direction now has real ground truth: it matches every operator
  report.**
  - How it's measured: `tools/closure_in_robot_frame.py`. Robot-forward in the IMU frame
    is measured from leg odometry while walking: ~[0, -0.07, -1.0], i.e. -z, consistent
    across 5 walks.

  | walk | Point-LIO closure (start frame) | operator |
  |---|---|---|
  | map_walk_01 | 3 cm behind, **9.6 cm right** | one foot-width right |
  | test_walk_01 | **13 cm behind**, 8 cm left | 9 cm behind |
  | marked_loop_03 | **14 cm behind** | 6 cm behind |
  | marked_loop_02 | **7 cm ahead**, 4 cm left | left foot 6 cm ahead |

- **pgo upstream broke this map; two principled fixes repaired it.**
  - **The failure.** 7 of its 10 loops paired scans facing **110-178 deg apart** (one
    loop walked each way). Those scored 0.09-0.15 m² against the 0.15 gate; the 3
    same-direction loops scored 0.02-0.05. A forward-only 123 deg LiDAR shares almost no
    surfaces between opposite views, so those loops are false by construction. Result:
    closure 0.10 -> **0.44 m** (43 cm *forward*).
  - **The fixes, in the patch:**
    - `loop_max_angle_deg: 60`: only try candidates facing within 60 deg, i.e. at least
      ~half the FOV shared;
    - `yaw_only_icp: true`: the same 4-DOF estimator as the localizer.

  | pgo variant on map_walk_01 | loops | closure | dz |
  |---|---|---|---|
  | upstream | 10 | 43 cm fwd, 7 cm right | -9 cm |
  | gate only | 7 | 6 cm behind, 7 cm right | -12 cm |
  | 4-DOF only | 11 | 10 cm fwd, 15 cm left | -2 cm |
  | **gate + 4-DOF (default now)** | 7 | **6 cm behind, 5.5 cm right** | -3 cm |

  `marked_loop_03` is unaffected: its one loop is same-direction. **pgo is not shown to
  beat Point-LIO alone** on these walks; both sit within ~5 cm of the operator's report.
  What pgo now provides is a map that is no worse.

- **Relocalising test_walk_01 on `results/map01/map.pcd`** (`tools/dwell_vs_home.py`;
  HOME = the mapping walk's first stand-still):

  | | --init 0,0,0,0 (start on mark) | --search (start unknown) |
  |---|---|---|
  | search result | (given) | #1 95.1 % inliers (x -0.04, y -0.10, yaw 5.4); #2 91.8 % is 23 cm away. No far-off rival |
  | test start vs HOME | 6.6 cm behind, 4.4 right, +4.65 deg | identical within 0.3 cm |
  | test end vs HOME | 18.7 cm behind, 1.8 left, +14.3 deg | identical |
  | ICP accepted | 138/140 | 138/140 |

  - **Possible strong consistency check (still to confirm).** The test walk's localised
    start (6.6 behind, 4.4 right, +4.65 deg) is within **1.1 cm and 0.1 deg** of where pgo
    put the *mapping* walk's end (6.4 behind, 5.5 right, +4.77 deg). If the robot was not
    moved between the two walks, the localiser recovered that pose almost exactly. Ask the
    operator.
  - **End vs start of the test walk:** ~12 cm behind, 6 cm left. Operator: 9 cm behind.
  - ~~Corrections jump 20-52 cm~~ **RETRACTED: wrong metric.** It compared the corrections'
    translations, which mixes in yaw x distance from the map origin (a 2 deg tweak 7 m out
    = 24 cm). See "Correction jumps" below for the right measure.

- **UNRESOLVED: heading.**
  - **What the sensors say.** At each walk's end, LiDAR scan-to-map registration, Point-LIO
    and leg-odometry's gyro all agree the chest is rotated +4.8 deg (map walk) and +9.6 deg
    (test walk, relative to its start).
  - **What the operator says.** Heading unchanged.
  - **Torso twist ruled out.** The joints (`tools/stance_heading.py`) show waist-yaw change
    <= 1.0 deg and mean hip-yaw change <= 1.2 deg on all 5 walks.
  - **Status.** Positions agree; headings do not. Not explained.

**Operator answers (2026-10-14).**
- The robot did **not** move between the end of `map_walk_01` and the start of
  `test_walk_01`. So the localiser putting the test start **1.0 cm / 0.1 deg** from pgo's
  map-walk end is a confirmed consistency check.
- "9 cm behind" was eyeballed relative to the test start and could be 12 cm. The localiser
  says 11.5 cm behind, 7 cm left.
- **One X2 foot-width = 12.5 cm**, so map_walk_01 ended 12.5 cm right. Point-LIO alone is
  ~4 cm off that (3 behind, 9.6 right). pgo is ~9.5 cm off (6.4 behind, 5.5 right): pgo
  is slightly *worse* here.

**Correction jumps: re-measured, and the operator's door-threshold hypothesis.**
- **Right metric.** How far the robot's MAP position moves when a correction is applied
  (old vs new correction on the same odometry pose; `tools/reloc_metrics.py`). On
  test_walk_01: **p90 ~1 cm, max 17 cm**. No frame-to-frame map speed exceeds 1.5 m/s;
  leg odometry peaks at 1.0 m/s. The driver's "max accepted jump" uses this measure now.
- **Where the > 5 cm corrections are.** All but three fall in 44-67 s and 81-84 s.
  - Operator: a 3-4 cm door threshold, a half-foot on it, a balance recovery in the final
    third before the stand.
  - The data agree. At 80-84 s, peak speed is 1.0 m/s (normally 0.6-0.75) and turn rate
    1.66 rad/s, the walk's maximum. At 59.5 s, leg odometry has a single -11.6 cm z blip.
  - **But the trigger is not only the threshold.** Point-LIO's height was already
    **+14-27 cm wrong** in both windows while leg odometry stayed flat (+-2 cm), then
    snapped back by 12-16 cm at 59.5 and 82.5 s. This is the known DR mid-walk height
    error, here at its worst. The localiser's free z chased it (one +51 cm z correction).
- **Variants on test_walk_01** (all `--init`; truth: start = map-walk end, end ~9-12 cm
  behind start):

  | accum_scans | lock_z | max jump | p90 | end vs start | start vs map-walk end |
  |---|---|---|---|---|---|
  | 1 | no | 17.0 cm | 0.9 | 11.5 behind, 7.3 left | 1.0 cm |
  | 1 | yes | 20.0 | 1.0 | 11.2, 6.8 | 1.2 |
  | 5 | no / yes | 23.3 / 21.4 | 1.4 / 0.9 | ~11, ~7 | 0.7 / 1.0 |
  | 10 | no / yes | 19.9 / 20.0 | 1.6 / 0.8 | ~11, ~6.5 | 0.7 / 1.1 |

  Accumulation does not help: kept at 1. `lock_z` (3-DOF x, y, yaw; **one level floor
  only**) is now the default because of the search, not the tracking: it removes
  marked_loop_02's impossible z = +0.52 m rival. Its ranking becomes a cluster of nearby,
  similar-heading answers. It fits this older map no better (0.158 m closure); that is
  the coverage problem.
- **For the controller.** Corrections of <= 17 cm at 1 Hz, concentrated where the
  odometry itself is glitching. Acceptable against a 1 m target. For 30 cm, smooth them in
  the publisher (blend over ~1 s) rather than in ICP. The real lever is Point-LIO's
  mid-walk height error, which is parked but now has a concrete navigation cost.

**Step 5 prepared (2026-10-15): live localisation node. Validated on the laptop; robot run pending.**
- **Shared code.** `nav_src/x2_nav/src/reloc_core.hpp` holds the search and tracking used by
  BOTH `localizer_offline` and the new `localizer_live`. The refactor reproduced the earlier
  `--init` and `--search` trajectories **bit-for-bit**.
- **`localizer_offline --local x,y,z,yaw`.** Searches +-1 m / +-30 deg (0.5 m, 10 deg; 175
  seeds) around a rough prior, using the first 3 s of scans (the stand-still). On failure
  (best inliers < 60 %) it slides to the next 3 s.
  - test_walk_01 from prior 0,0,0,0: 99.7 % vs 98.4 % for a rival 30 cm / 4 deg away. A
    single standing view is less distinctive. Tracking converges to the same answer either
    way; 2.3 s of search on the laptop.
- **`localizer_live`.**
  - **Data flow.** Subscribes `/aft_mapped_to_init` + `/cloud_registered` and pairs them by
    stamp. Callbacks only queue; one worker runs the startup local search, then tracks
    EVERY frame in order.
  - **Outputs.** `/x2/localization/odometry` (nav_msgs, frame `map`, nothing until
    localised) and `/x2/localization/status`. **Never `/tf`, never commands.**
  - **Laptop validation.** Fed test_walk_01's recorded odometry + clouds by `ros2 bag play`
    at 0.5x and 1.0x (~9x real time). Output poses AND the ICP attempt log are
    **bit-identical** to `localizer_offline --local` (1397/1397, 140/140). Queue <= 5, no
    unpaired messages.
  - **Stopping.** `ros2 run` does not forward SIGINT to the node; the node kept running.
    Start the binary directly and stop it with `pkill -INT -x localizer_live` (exits in
    ~1 s, log flushed per line).
- **On the robot (2026-10-15, static check: robot wherever it stood, no walk, no recording):**
  - `deploy_nav_robot.sh` built x2_nav on soc1 in 1.5 min. soc1 has GTSAM too (4.2.0).
    `x2_ultra.yaml` is identical on robot and laptop.
  - **Bug caught by the check.** `--init 0,0,0,0` reached the node as an INTEGER array
    and the node (declares doubles) aborted. `live_slam.sh` now always sends decimals.
  - **Works.**
    - Startup search 6.7 s on the Orin (175 seeds). The 68-frame backlog drained in ~10 s;
      then queue 1, i.e. the pose is < 0.1 s behind.
    - ICP 31/31 accepted.
    - CPU: localizer_live ~25 % of one core, 130 MB; Point-LIO ~41 %.
  - **Its answer is NOT trustworthy yet.** About 0.7 m behind and 1.8 m left of the old
    home, turned 33 deg clockwise. The top 3 nearly tie (85.0 / 84.2 / 84.0 % inliers,
    0.5-0.9 m apart), and refine fitness is 0.015 m² against ~0.003 on test_walk_01. The
    robot was not on a mark; to be checked against where it actually stood.
- **Robot integration:**
  - `tools/deploy_nav_robot.sh` syncs `nav_src`, the three FASTLIO2_ROS2 packages, the
    patch and `maps/map01.pcd`, then builds on soc1 with `bootstrap_nav_ws.sh --robot`
    (x2_nav only; no GTSAM there, pgo_offline skipped).
  - `live_slam.sh --localize MAP [--init x,y,z,yaw]` starts the localizer after Point-LIO
    and before the recorder; `--status` shows it, `--stop` stops it.
  - `record_walk.sh` records `/x2/localization/{odometry,status}` when present.
  - Operator steps: `RUNBOOK_live_localization.md`.

**Step 5 done (2026-10-15): first LIVE localisation walk, `loc_walk_01`**
(`RUNBOOK_live_localization.md`; new tape mark near the old home; office -> corridor -> office).
- **The run.** 170 s recorded (50 s stand, 82 s walk, 38 s stand).
  - Live: LOCALISED in 5.3 s on the Orin, 97.6 % vs a 93.0 % rival.
  - 323/331 ICP accepted over 5.5 min; queue 1, no unpaired messages; clean stop.
  - One person walked around during the walk.
  - Operator's return to the mark: left foot 9 cm behind + 5 cm right, right foot 1 cm
    behind + 5 cm right, heading right. Mean **~5 cm behind, ~5 cm right**.

  | source | closure (end vs start, start heading) | heading |
  |---|---|---|
  | **live localizer (robot)** | **6.1 behind, 5.3 right** | -2.6 deg |
  | offline localizer (laptop replay) | 6.5 behind, 4.7 right | -2.7 deg |
  | live Point-LIO alone | 7.1 behind, 5.7 right | -2.6 deg |
  | offline Point-LIO alone | 7.3 behind, 6.8 right | -2.5 deg |

  The live end-vs-start is within ~1-2 cm of the operator's measurement.
- **Start vs the old home.** Live and offline agree to 0.1 cm: the new mark is ~30 cm
  right of the old one, turned ~7 deg clockwise. Not verifiable; the operator placed it
  "about there".
- **Latency** (bag receive time minus scan-end stamp, PTP clocks):
  `/x2/localization/odometry` median **22 ms**, p95 156 ms, max 219 ms. Point-LIO's own
  output: 21 / 26 / 50 ms. The p95 is frames queued behind a 1 Hz ICP attempt on the Orin.
- **Mid-walk the live pose is worse, and the cause is LIVE Point-LIO's height.**
  - Live vs offline map pose: median 2 cm, **p95 18 cm, max 33 cm, max 8.7 deg**. All of
    it falls in 50-125 s.
  - In 80-125 s **live Point-LIO's height swung +39 cm then -24 cm**, while leg odometry
    was flat (+-2.5 cm) and the offline replay stayed within +-9 cm.
  - The live ICP shows it: in 80-125 s, 38/45 accepted at refine fitness 0.026 m², vs
    offline 45/45 at 0.007. Before and after the window they agree to ~1 cm.
  - So the parked "DR costs mid-walk height" problem is **worse live than in replay**,
    and it is now **the largest mid-walk localisation error** (up to ~33 cm). The
    localizer (3-DOF) cannot correct it: the distorted attitude and height bias its
    horizontal fit.
  - Fine for the 1 m target; in the way of 30 cm.

**Navigation acceptance target** (operator, 2026-10-14): the robot ends inside a
**1 m x 1 m area** at each waypoint.

# Waypoint follower (2026-10-15): stage A, built and tested OFFLINE ONLY

**Nothing here has run on the robot yet.** Stage A is the laptop stage: code, a simulator,
an end-to-end test against a fake robot, and an independent review.

## What it does

The operator drives the robot to a spot and saves the localised pose under a name (`mark`).
A route is an ordered list of names. The follower walks **straight legs** between them, so
waypoints go where each leg is clear: doors, corridor corners. **There is no obstacle
avoidance**; the operator is the obstacle avoidance (stick or e-stop).

Per leg:
1. **TURN.** Turn in place until the heading is within 10 deg of the bearing to the goal.
2. **WALK.** Walk at <= 0.2 m/s (slowing to >= 0.08 m/s within 0.5 m of the goal), steering
   toward it. If the heading drifts > 30 deg off, it stops and turns again; the approach line
   is rebuilt from where it is.
3. **ARRIVE.** Within 0.25 m, or passing abeam of the goal inside 0.4 m: zeros, wait for mc to
   stand, then measure where it actually stopped (mean of 1 s of poses).
4. **ALIGN** (optional, last waypoint): turn in place to the waypoint's saved heading.

```
./tools/follow.sh mark NAME            # robot still, localised; publishes nothing
./tools/follow.sh list
./tools/follow.sh plan --from S A B    # preflight + legs; publishes nothing
./tools/follow.sh shadow A B           # operator drives, follower computes; NO publisher
./tools/follow.sh go --from S A B [--align-final]   # walks; typed GO or --confirm
./tools/follow.sh stop                 # SIGINT to a running follower, from another terminal
```

Files: `tools/follower_core.py` (all decisions, pure Python), `tools/waypoint_follower.py`
(ROS on soc1), `tools/follow.sh` (laptop, `ssh -tt`) and `tools/follow_robot.sh` (soc1
environment). Waypoints live in `maps/<map>_waypoints.json` on soc1, with the sha1 of the map
they were captured on.

## Facts measured for it (recorded data only)

- **Turn sign, lag, speed, heading:** README "Steering facts for the waypoint follower".
- **The chest IMU is 0.11-0.15 m ahead of the point the robot turns about.**
  - Fit `chest = centre + Rz(heading) @ offset` over slow in-place turns: map_walk_01 x3,
    marked_loop_02 x1, fit rms 1-2 cm. Fast turns while walking fit walking arcs instead
    (offsets 0.2-0.6 m sideways) and were excluded.
  - Static tf alone puts the IMU 0.09 m ahead of torso_link.
  - Without this, a 180 deg turn in place moves the measured position by 2 x 0.13 = 0.26 m.
    In simulation, arrivals followed by ALIGN grew from 0.16 m to 0.39 m before the fix.
  - **The follower steers and measures the turning centre**, chest - 0.13 m forward, and
    saves waypoints the same way.
- **Gait sway on the live heading:** p50 3.4 deg, p95 10.4 deg, max 24.7 deg around a 2 s mean
  (loc_walk_01, operator speed). Standing: p95 0.12 deg. The follower steers on a 0.6 s
  circular mean.
- **Live localisation, loc_walk_01:**
  - Pose at 10.0 Hz, never a gap > 0.1 s.
  - Largest per-update pose step 0.224 m, which is an accepted ICP correction.
  - Accepted correction jumps: max 0.223 m, p95 0.081 m.
  - Max consecutive ICP rejections: **7**, in the height-swing window; 8 rejections in total.
- **The follower's own heading on live data** (`heading_check.py`, F_BODY through the
  follower's `heading_from_quat`): median +2.3 deg vs direction of travel on straight spans,
  within the +-3 deg estimate.

## Limits and why (`follower_core.Params`)

| Limit | Value | Why |
|---|---|---|
| forward / turn caps | 0..0.20 m/s / +-0.30 rad/s, sideways 0 | hard caps, in code twice and in CLAUDE.md #15 |
| pose silent / old | 0.5 s / 1.0 s | 10 Hz, no gap > 0.1 s seen |
| ICP rejections in a row | **8** | loc_walk_01 max was 7. The plan said 3, which would have stopped that walk mid-route. |
| pose jump per update | **0.4 m** / 15 deg | accepted corrections reach 0.22 m. The plan said 0.3 m, too close. |
| no progress | **6 s** | min speeds 0.08 m/s, 0.10 rad/s. The plan said 5 s. |
| wrong way | 25 deg against the turn command / 0.3 m away | turning judged on the robot's own rotation, which a position correction cannot move |
| leg line | 1 m sideways | localisation error mid-walk up to 0.33 m |
| start | within 0.3 m / 15 deg of the `--from` waypoint | catches a wrong-but-confident localisation (the static check once tied 85.0/84.2/84.0 %) |
| leg length | 10 m; time limit length/0.08 + 30 s | |
| mc start | 4 s from our first command | 0.23 s normal, 2.6 s behind an animation |

**Stops, sends zeros and never resumes on:**
- any stick input from the remote (forward, turn or sideways, even 0.02);
- another program publishing as `pnc`;
- the remote's ~49 Hz stream silent > 1 s (controller off or disconnected);
- mode not STAND/LOCOMOTION_DEFAULT, or GetMcAction silent > 1 s;
- each localisation limit above, plus a non-finite pose;
- Ctrl-C, Ctrl-\ (SIGQUIT), SIGTERM, SIGHUP. Ctrl-Z is ignored.

Zeros go out *before* anything is printed, and printing happens on its own thread, so a
frozen (Ctrl-S) or dead terminal cannot hold them back.

**After every run:** a "did it stop?" check on **leg odometry** (independent of localisation),
which says "operator is driving" rather than raising an alarm after a takeover.

**Refuses to start, publishing nothing, unless:**
- every check above passes with the robot standing and the remote idle;
- the localizer runs on `maps/<map>.pcd` and that file's sha1 matches the waypoints';
- it holds `/tmp/x2_motion.lock`, which `loco_cmd_test.py` now takes too. The lock is taken
  before the GO prompt and the kernel drops it on any death.

## Testing

- **`tools/test_follower.py`:** the real `run_route` against a simulated robot and mc in
  virtual time, ~40 s.
  - **Scenarios:** 48 (nominal, model errors, every fault, every refusal), run twice: with
    mc's 1 s expiry, and **without it**, so the follower's own zeros alone must stop the
    robot.
  - **Invariants on every run, against the rule's literal numbers:**
    - caps;
    - a continuous >= 1 s zero tail (>= 15 messages, no gap > 0.1 s);
    - nothing sent when refused;
    - robot at rest afterwards;
    - for faults, a deadline for the last non-zero command.
  - **Plus:** 300 random routes, and a shadow run.
  - **Simulated arrival error** (estimate, 760 arrivals): median 0.16 m, p95 0.22 m, max 0.33 m.
    True end <= 0.45 m with up to 0.15 m of slowly varying localisation bias.
- **`tools/test_follower_ros.sh`:** the real `waypoint_follower.py` as a subprocess against a
  fake robot node. Fully isolated (`ROS_LOCALHOST_ONLY=1`, private domain), with laptop-only
  fake `aimdk_msgs` built from the field layout read on soc1
  (`tools/test_fixtures/aimdk_msgs_fake`, never deployed). 23 cases:
  - mark/list/plan;
  - a nominal route;
  - SIGINT, SIGHUP, SIGTERM, SIGQUIT;
  - forward and turn-only takeovers, another pnc publisher;
  - localisation freeze, controller loss, e-stop;
  - start off the waypoint, SIGKILL, two runs 0.05 s apart, no terminal, changed map;
  - shadow publishing nothing.

  It found three things the core tests could not:
  - an interpreter abort on exit (rclpy spin thread not joined);
  - DDS discovery slower than the first 2 s preflight;
  - the zero tail must be checked on the wire.
- **Independent review**, as a workflow: four reviewers (stop paths, control, robot
  integration, tests), then one skeptic tasked with refuting each finding.
  - 26 findings, 23 confirmed, none critical. All 23 are fixed; this section describes the
    fixed code.
  - **Medium:**
    - two runs could pass the old PID-file check together and send contradictory turns
      (reproduced);
    - Ctrl-\ killed it without zeros;
    - a Ctrl-S-frozen terminal blocked the abort's zeros;
    - the after-stop check read the localisation pose, so it reported "0.0 m" exactly when
      localisation had died, and shouted "e-stop" at an operator who had taken over to steer;
    - a re-turn loop near the goal;
    - no physical check of the start;
    - nine weak tests. Examples: raising MAX_ANG to 0.45 passed both suites, and a broken
      controller-loss stop passed because no deadline was asserted.
  - **Mutation check of the strengthened suite:** 15 of 16 deliberately broken followers are
    caught. The survivor arms the turn watchdog before mc reports walking. No realistic case
    makes that matter: the 4 s start limit always fires before the 6 s stall check. The
    arming is kept as harmless margin, without a separate test.

## What the tests cannot show (stages B and C)

- **mc dropping a `pnc` command with no zeros following.** Every simulator check of it tests
  the simulator. Stage C kills the follower mid-walk on purpose. What mc's own log says
  (soc0 `/agibot/data/log/log_20261014_104421/mc/`, read 2026-10-21) about the two live tests:

  | | our last non-zero `pnc` | our last zero | mc `has been expired, clear command` |
  |---|---|---|---|
  | live test 1 | 11:26:12.300 | 11:26:13.309 | 11:26:13.534 (+1.23 s after the last non-zero) |
  | live test 2 | 11:33:15.829 | 11:33:16.838 | 11:33:17.084 (+1.26 s after the last non-zero) |

  Our times come from `loco_live_0{1,2}.csv` on soc1; PTP puts both panels on one clock.
  - **mc does expire `pnc`.** The expiry line does not name the source. But the remote
    refreshes `rc` at ~49 Hz while connected, so only `pnc` had gone quiet.
  - **It fired ~1.25 s after the last non-zero command, and only ~0.24 s after our last zero.**
    So either zeros do not refresh the 1000 ms timeout, or the timer works some other way.
    Both readings put a mid-walk death at a stop ~1.25 s after the last command. That is
    still to be shown on the robot (stage C).
  - **Answered by C2 (section "Stage C with follower v2"): zeros DO refresh it.** mc clears the
    command 0.21-0.25 s after our last message of any kind. A follower killed mid-walk was
    stopped by mc alone.
- **The remote's stream when the PS5 controller drops out: answered from the vendor's own log.**
  - `soc0_rc` (`/agibot/data/log/log_*/rc/rc.log`) logged `Gamepad disconnected` 4 times
    (2026-10-04, -07, -09, -13).
  - Each time, 0.4-1.6 s later, it logs `手柄信号断开，直接返回, 不再发布速度消息` ("gamepad
    signal disconnected, returning; **no longer publishing velocity messages**").
  - So the follower's "remote silent > 1 s" check detects a dead controller.
  - mc logged no mode change within a minute of any of the four. What mode the robot was in
    then is unknown.
  - The controller-off test proposed for stage B was dropped: the log answers the question,
    and what a standing robot does when its controller vanishes is unknown.
- **Pure turn-in-place through `pnc`** (forward 0, angular 0.1-0.3), and speed tracking at a
  steady 0.08-0.2 m/s. Neither has been seen.
- DDS discovery time on soc1 for the follower's topics, and the GetMcAction round trip at
  5 Hz in Python next to the localizer.

## Stage B (2026-10-21): waypoints + shadow run on the robot. Nothing moved by itself.

**Waypoints** (`maps/map01_waypoints.json` on soc1, map sha1 `e471291933d4`, identical to
the laptop's `results/map01/map.pcd`):

| name | x | y | heading |
|---|---|---|---|
| home | -0.16 | -0.28 | -7.9 deg |
| office_door | 4.54 | 1.33 | 35.1 deg |
| desk_entrance | -0.57 | 4.81 | 150.1 deg |
| seating_guest | -0.56 | 2.07 | 170.2 deg |

All four are in the office. A laptop replay of the same walk agrees with the saved
positions within 0.5-8.3 cm and 1.5 deg.

**Shadow route** home -> office_door -> desk_entrance -> seating_guest -> home, operator
driving: COMPLETED in 112 s. Bag `data/bags/shadow_walk_01`, follower logs
`results/shadow01/`.
- **The live system was healthy throughout.**
  - Preflight on soc1 took 1.8 s, DDS discovery included.
  - Not one pose-stale, status, mode-unknown or remote-silent trip in 112 s. GetMcAction
    and the remote's stream are both fine on the real bus.
  - The after-run stop check (leg odometry) read 0.010 m/s.
- **Turn direction, follower vs operator:** agree 264, disagree 56.
  - Leg 1: 78/81 agreed; leg 3: 80/80.
  - The disagreements are where the operator drove differently from the plan: leg 2 while
    walking (14) and leg 4's first turn (30, the operator turned right where the follower
    would have turned left).
- **All 8 WOULD ABORT events are operator driving, not follower faults:**

  | event | cause |
  |---|---|
  | `pose jumped 16.4 / 17.3 / 18.4 deg in one update` (x3) | real chest rotation in full-stick turns (1.0 rad/s); leg odometry shows 14-16.6 deg per 0.1 s at those moments, and no ICP correction there exceeded 1.4 deg |
  | `1.0x m off the straight line` (x3) | operator left the line on legs 2 and 4 (see clearance below) |
  | `turning: no rotation for 6 s` | operator paused after office_door |
  | `rotated 32 deg AGAINST the command` | operator turned right, the follower would have gone left |

- **The 15 deg per-update heading-jump limit stays.** Chest heading change per 0.1 s over
  the whole 11 min session:
  - no turn command: max 6.2 deg;
  - turn commands up to 0.35 rad/s (the follower's cap is 0.30): max 6.3 deg, p99 5.6 deg;
  - 0.6-1.0 rad/s: max 17.9 deg.

**Two legs are blocked** (operator, 2026-10-21: another robot, 126 cm tall, parked in the
office, and a single-seater sofa, ~70 cm, next to the couch), from a map check of points
0.25-1.5 m above the local floor within 0.35 m of each straight line:
- **office_door -> desk_entrance:** a dense cluster 3.0-4.25 m from the door, around 0.7 m
  high (desk height). The operator's path went around it.
- **seating_guest -> home:** a dense cluster in the first 0.75 m, around 1.1 m high.
- **Caveat:** every leg, including the cleanly walked leg 1, also shows a thin uniform
  background (~50-90 points per 0.25 m). A map-only clearance check is not reliable yet.
  And one obstacle is a robot that can move: the map cannot be the obstacle authority.

**Localisation at the far end of the office (y ~ 6-7.6): 53 ICP rejections in a row**,
10:39:41-10:40:33. `mark` refused a waypoint there, correctly, and a follower run would
stop there.
- **Cause: Point-LIO's height.** Chest height read +0.46..+0.55 m there. The replay
  reproduces it (+0.55 m in that minute), and it returns to 0.00 back at home. With
  `lock_z` the localizer trusts that height, so the scan floats above the map and stops
  matching.
- The shadow run itself, in the middle of the office, had 0 rejections. Session total:
  1173/1230 accepted (95.4 %).
- **Experiment (replay):** height free during tracking accepts 669/670 vs 617/670 locked.
  - Horizontal pose vs locked: median 1 cm apart, p95 10 cm, max 33 cm. Which one is right
    where they differ is not known.
  - End vs home: locked 3.2 cm behind / 10.4 cm right, free 3.7 / 12.3. Operator: ~7 cm
    right.
  - Heading -6 deg vs "facing the right way" by eye: the open heading discrepancy again.
  - `lock_z` exists for the start-up *search* (a z = +0.52 m rival on marked_loop_02), not
    for tracking. Candidate change: lock z in the search only. **Not made**; needs the
    multi-walk check.

**Recorder bug, fixed.** `shadow_walk_01` has no `/x2/localization/*` and no
`/aft_mapped_to_init`.
- **Cause:** `record_walk.sh` dropped topics absent at its preflight. The localizer
  publishes only after LOCALISED, so they were absent.
- **Fix:** they are now always requested (`OWN_TOPICS`, standard types). rosbag2 subscribes
  to them when they appear: tested on the laptop, a topic that appeared 4 s after the
  recorder started was recorded, then "All requested topics are subscribed".

## Stage C1 (2026-10-21): the walking controller does not track small commands

**C1:** `go --from home c1 --fwd-max 0.12`, a 3.06 m leg with a 39 deg left turn first.
**ABORTED** after 9 s: `turning: no rotation for 6 s`. The stop worked as designed: zeros,
then leg odometry 0.002 m/s.
- **mc took the command.** It logged `Set new input: source: pnc`, switched to
  LOCOMOTION_DEFAULT (`rl_foundationwalk`) and stayed there with no input switch until our
  zeros. The bag has the pnc stream: ang +0.300 steady.
- **The robot barely turned.** About 4 deg right in the first 2 s (the stand-to-walk
  shuffle), 12 deg left in the next 2 s, then **0.001 rad/s** for 4.5 s while stepping.

**Calibration drive, operator, same bag (`data/bags/follow_c_01`).** Leg odometry, cross-checked
against Point-LIO.
- **Turn in place, command held about constant for >= 1 s (0.25 s bins): a STEP at ~0.5 rad/s.**

  | \|ang\| command | yaw rate, median |
  |---|---|
  | <= 0.20 | 0.000 |
  | 0.30 (C1, steady) | 0.001 |
  | 0.40-0.45 | 0.03 |
  | 0.45-0.50 | 0.11 |
  | 0.50-0.55 | 0.48 |
  | 0.55-0.90 | ~0.95 |

  The operator confirms it: "right, barely pushed" (-0.14) gave no response at all.
- **Walking forward: no slow walk exists.** Stick held at 0.10-0.13 m/s for 7 s:
  - the first 3 s crept at 0.02-0.09 m/s;
  - then the robot walked at **0.42-0.51 m/s** while the command stayed at 0.104-0.128
    (Point-LIO: 0.464 m/s, leg odometry 0.453 over the steady 4 s).

  This matches loc_walk_01 and live_walk_01: commands of 0.1-0.2 gave ~0.4 m/s. Those had
  been read as deceleration artefacts of an unsteady stick; they were real.
- **Turning while walking does track small commands:** 0.2-0.3 rad/s gives ~0.27 rad/s
  (stage B data).
- **mc's walking-policy config** (`rl/foundationwalk_config.yaml`, read-only) has
  `cmd_threshold: 0.1`, `vel_yaw_cooldown_speed: 0.25`, `vel_yaw_cooldown_sec: 0.6`,
  `filter.max_acceleration: 2.0`. The names fit what was measured; what they do exactly is
  not documented.

**Why the tests did not catch it.** The simulator tracked commands linearly, so it encoded the
very assumption C1 tested. A reviewer had flagged that class of risk in general.

**Consequences for the follower:**
- Turning in place needs commands above ~0.5 rad/s, then turns at ~0.5-1.0 rad/s.
- Any forward command from ~0.12 to 0.2 gives about 0.45 m/s; the 0.2 m/s cap limits the
  command, not the speed.

**Follower v2 (2026-10-21, operator approved: in-place turn 0.6 rad/s, walking ~0.45 m/s).**
- **TURN:** a fixed +-0.6 rad/s (turn cap 0.3 -> 0.6, rule #15). The command stops when the
  remaining angle is under max(15 deg, measured rate x 0.7 s), with the rate taken as at least
  0.6 rad/s.
  - Measured carry-on after an in-place release: median 11 deg, max 28 deg, over 6 operator
    releases at 0.4-1.7 rad/s, i.e. ~0.25-0.4 s. The 0.6 s heading filter adds ~0.3 s.
  - The cut-off errs short: steering while walking finishes the turn. An overshoot past 30
    deg would re-turn and oscillate, as the 1.2-1.5 rad/s simulator cases showed before this.
  - No re-turn for 1.5 s after a turn.
- **WALK:** one forward command of 0.15 (above mc's 0.1 threshold), steering <= 0.3 rad/s.
  Forward stops 0.35 m from the goal and the robot coasts in. No slowing near the goal: below
  0.1, mc stops walking.
- **New stop:** moving faster than 0.8 m/s over 1 s of poses.
- **Simulator rebuilt on the measured policy** (in-place step at 0.5, creep then ~0.45 m/s).
  It reproduces C1 (a policy that ignores the in-place turn ends in `no rotation for 6 s`).
  - 48+ scenarios, each with and without mc's expiry, plus 300 random routes: all pass.
    Simulated arrival error median 7.5 cm, p95 16 cm, max 23 cm.
  - 18 of 19 mutants caught. The survivor removes the 1.5 s no-re-turn window, which the
    earlier cut-off makes redundant in simulation; kept as margin.
  - ROS end-to-end: 23/23, with legs lengthened to 3 m so faults land mid-walk.
- The crash helper now kills 4 s into the walk, past the ~3 s creep, so C2 tests mc's expiry
  at walking speed. (Measured afterwards: at 0.15 there is no 3 s creep, see below. The kill
  landed at full speed anyway.)

**Also in this session:** `live_slam.sh --stop` at 11:41:35 ended the localizer (its log
ends with `signal_handler(signum=2)`). A plain `--start` (no `--localize`) at 11:42:41 then
ran Point-LIO only, so the calibration has leg odometry and Point-LIO but no map pose. That
start was still running 20 min later; stopped from the laptop.

## Stage C with follower v2 (2026-10-21): C1, C2 (crash) and C3 all clean

Bag `data/bags/follow_c_02` (3.0 GB, with the localization topics). Follower logs in
`results/stagec/follow_20261021_12*`. mc's log: soc0
`/agibot/data/log/log_20261021_101001/mc/`. Operator on the controller throughout; **no stick
input during any run** (the first non-zero `rc` after C2 is at 12:34:27.7, the operator
driving the robot back).

| run | leg | outcome | stop vs waypoint (map) | operator |
|---|---|---|---|---|
| C1 | home -> c1, 3.07 m, turn +49 deg | COMPLETED, 7.3 s | 0.14 m (0.09 short, 0.10 left) | "came to the tape" |
| C2 | c1 -> home, 3.01 m, turn -156 deg | follower SIGKILLed 3.95 s into the walk (by design) | - | stopped by itself |
| C3 | home -> office_door, 4.97 m, turn +32 deg | COMPLETED, 13.6 s, one re-turn | 0.11 m (0.06 short, 0.09 left) | at the door (no tape) |

**C2: mc stops a dead follower by itself.**
- Our last command: 12:34:04.971 (forward 0.15, ang -0.05), the follower's last tick before
  the SIGKILL. The robot was walking at 0.54 m/s.
- mc logged `has been expired, clear command` at 12:34:05.185, **+0.21 s**.
- Leg-odometry speed (0.3 s windows) after our last command: +0.5 s 0.45, +0.75 s 0.24,
  +1.0 s 0.10, +1.25 s 0.03, one settling step at +1.5 s (0.12), below 0.05 m/s for good at
  +2.35 s. **It travelled 0.37 m after the last command.**
- Normal stops with zeros, for comparison: C1 below 0.05 m/s at +1.05 s, 0.27 m; C3 +1.40 s,
  0.17 m. A dead follower costs ~0.2 s of expiry plus about one extra settling step.

**mc's command expiry, all 8 observed (live tests of 2026-10-14 and C):** it fires 0.21-0.25 s
after our last message, zeros included. The log stamps all fall on .x34/.x84 s, so mc seems
to check on a 50 ms cycle.

| when | our last message | expiry | delay |
|---|---|---|---|
| live test 1 | 11:26:13.309 (zero) | 11:26:13.534 | 0.225 |
| live test 2 | 11:33:16.838 (zero) | 11:33:17.084 | 0.246 |
| C1, end of the zero tail | 12:31:48.452 | 12:31:48.685 | 0.233 |
| C1, end of the exit zeros | 12:31:52.461 | 12:31:52.685 | 0.224 |
| C2, follower stall (below) | 12:33:57.421 | 12:33:57.635 | 0.214 |
| C2, SIGKILL | 12:34:04.971 | 12:34:05.185 | 0.214 |
| C3, end of the zero tail | 12:35:30.361 | 12:35:30.585 | 0.224 |
| C3, end of the exit zeros | 12:35:34.405 | 12:35:34.635 | 0.230 |

**Walking at forward 0.15: no 3 s creep.** The walk reaches 0.3 m/s 0.55-0.70 s after the
first forward command (4 walk starts), then runs at 0.45-0.6 m/s (leg odometry, 0.4 s
windows). The highest speed over 1 s of map poses was 0.56 m/s in every run (stop at 0.8). The
3 s creep of the calibration drive was at 0.10-0.13, near mc's 0.1 threshold.

**Arrival heading.** The follower arrives facing the way it walked; it turns to the waypoint's
saved heading only with `--align-final`.
- After C1 the robot stood at 51.4 deg in the map.
- The operator then placed it on the c1 tape facing the arrow: 12.1 deg (C2 preflight). When
  c1 was marked: 3.3 deg.
- So the map puts the arrival 39-48 deg left of the arrow; the operator judged ~30 deg by eye.
- The two hand placements on the same tape differ by 9 deg (within the 15 deg start check).

**C3: an uncommanded sidestep and 44 deg left turn while walking, ~1.4 m before the door.**
- 12:35:23.9-24.5 (turning centre about (2.94, 0.49) -> (3.06, 0.75)): the chest moved 30-45 deg
  to the LEFT of where it faced (travel 58-74 deg, heading 25-30 deg). No sideways command
  exists (`lateral` is always 0); steering was +0.06 -> -0.07.
- 12:35:24.5-25.0: heading 24.5 -> 68.8 deg. Leg odometry shows the same turn to within 3 deg,
  so it is real motion, not a localization jump. The waist yaw stayed within +-11 deg and
  both hip yaws swung: the legs turned, not just the torso.
- The follower re-turned (`-33 deg off`). The right turn carried on LEFT another 13 deg before
  it took (heading 49 -> 62 deg); the "25 deg against the command" stop was not reached.
  It then walked on and arrived 0.11 m from the waypoint.
- **Cause unknown.** Not seen on the other legs. Candidates: something on the floor there, a
  foot slip. Ask the operator what is on the floor at that spot.

**C2: steering had no visible effect for the first ~1.5 s of the walk.**
- The turn stopped 20 deg short (-124 vs -144 deg), as designed.
- Steering -0.12..-0.27 for 1.5 s: heading -134 -> -124 -> -130 deg, while walking at
  0.35-0.54 m/s. Then it tracked: -130 -> -156 deg in 1.5 s (~0.3 rad/s).
- The robot walked 0.6 m off the line (fence 1 m) before steering took hold.
- C1 (turn stopped 25 deg short) and C3 (22 deg short) peaked at 0.37 and 0.36 m off the line.

**One follower loop stall: 0.343 s.**
- C2, 12:33:57.42, 0.45 s after the first command, during the stand -> walk switch. The CSV
  shows the missed ticks then ran back to back.
- mc expired the turn command 0.21 s into the gap, so the turn was dropped for ~0.13 s.
- **Rare:** 1 gap over 75 ms in ~2,580 ticks (stage B shadow, both C1s, C2, C3; the shadow
  run's 2 s gaps are its own hold-off). The other gaps were at most 57 ms.
- **Cause not identified.** Candidates: the CSV write on the control thread (the disk was
  taking a 3 GB recording), CPU scheduling on the Orin, Python's garbage collector. None is
  measured.
- **It fails safe** (mc stops the robot), but mid-walk it would make the robot start to stop.

**C4 (2026-10-22): two legs and the first final align, clean.**
`go --from home c1 office_door --align-final`, bag `data/bags/follow_c_03` (1.3 GB), log
`results/stagec/follow_20261022_100750_16542.*`. COMPLETED; no stick input, peak 0.57 m/s, no
loop stall (no tick gap over 75 ms inside a leg). Operator: "it went so good".

| | stop vs waypoint (map) | turn: stopped short / carried on | max off the line |
|---|---|---|---|
| leg 1, home -> c1 (turn +52 deg) | 0.22 m (0.08 short, 0.21 left) | 32 deg / 19 deg | 0.29 m |
| leg 2, c1 -> office_door (turn -49 deg) | 0.21 m (0.03 short, 0.20 right) | 26 deg / 14 deg | 0.20 m |

- **Between legs** it stood 3.9 s at c1 (zeros, wait for STAND, 1 s measurement), as designed.
- **Align at the door:** it starts at the 0.35 m trigger, while the robot still coasts. The
  turn command (+0.6) ran 0.7 s: heading -10.9 -> 10.4 deg, then carried on 16 deg to 26.8 deg.
  **It ended 8.3 deg short** of the saved 35.15 deg.
- No drift like C2's after either turn (both ~50 deg).

**Where the stop error comes from, all 4 arrivals so far.** After the forward cut the robot
coasts 0.21-0.34 m, in a direction 18-27 deg off its heading, to either side (C1 +18, C3 -20,
C4 c1 +27, C4 door -24). The along-track error is small (-0.03 to -0.09 m), so the 0.35 m
trigger fits. **The sideways error (0.09-0.21 m) is now the main error.** All 4 arrivals are
within 0.22 m by the map.

**C5 attempt (2026-10-23): interrupted by hand, ABORTED in the final align.**
`go --from home c1 home --align-final`, bag `data/bags/follow_c_04`, log
`results/stagec/follow_20261023_105052_12806.*`. The operator **physically pulled the robot
away because someone walked in front**; no stick input (`rc` all zero). So this is not a clean
read. When exactly the operator held it is not yet confirmed.
- **Leg 1** as before: c1 0.16 m (0.02 short, 0.15 right).
- **The turn at c1 went LEFT, +153 deg**, although `plan` said "179 deg right": `plan` assumes
  the robot reaches c1 facing along leg 1, but it arrived at 52 deg. The turn stopped 24 deg
  short. The robot's legs stepped normally (knees 8-30 deg per 0.5 s).
- **Leg 2, all with no stick input.** Operator: "i did it during the way home after c1. i just
  nudged it to the left"; the 19.25 s yaw "could have been me". So these three are most
  likely the nudge. Operator: **nobody touched it during the turn at home.**
  - 19.25-19.5 s: heading -149 -> -117 deg in 0.25 s with straight steering, legs stepping
    normally. Leg odometry agrees. It caused a re-turn 0.70 m from home.
  - 21.0-21.5 s: heading -153 -> -167 deg with almost no leg motion (knees <= 2.3 deg).
  - 21.55-21.8 s: the turning centre moved 0.25 m sideways in 0.25 s.
- **Final align (+172 deg, left):** heading -173 -> -96 deg from 22.9 to 25.2 s, with little
  knee motion (<= 1.7 deg per 0.5 s).
  - **Correction:** this was first read here as "not the robot's own steps, so turned by hand".
    Wrong: the rerun's align (nobody near it) also turned ~20 deg per 0.25 s with knee motion
    <= 2 deg. mc's in-place turn can rotate with little knee motion.
- **Then the robot stood still for 6 s with a turn command active: UNEXPLAINED.** 25.2-31 s:
  heading and position constant, mode `LOCOMOTION_DEFAULT`, our +0.6 arriving at 20 Hz with no
  gap (so mc did not expire it), no `Set new input`, and **mc logged nothing at all** in the
  window (its last timing warnings were 6 s earlier).
  - Not stale data: the joint stream ran at 500 Hz with advancing stamps, and 1-4 of the 12
    leg joints changed per 0.25 s, as when standing still normally.
  - The legs moved the moment our zeros arrived (31.0 s). mc auto-stood at 10:51:25.8.
  - The follower's `aligning: no rotation for 6 s` stop ended it: zeros, `stopped`.
  - **1 of 14 in-place turns** since follower v2 (C1 1, C2 1, C3 2, C4 3, C5 try 4, rerun 3).
    It followed the operator's nudges; whether they matter is unknown.
- **Lesson:** the follower cannot see a hand on the robot. **Only the stick cancels a run at
  once** (the follower sends zeros and never resumes).

**C5 rerun (2026-10-23): COMPLETED, and the map agrees with the tape.**
`go --from home c1 home --align-final`, bag `data/bags/follow_c_06`, log
`results/stagec/follow_20261023_111647_42963.*`. No stick input, no command gaps.
- **c1: 0.04 m** (0.04 short, 0.01 right). The turn at c1 went left (+176 deg planned).
- **Home, after the align, in the home arrow's frame:**

  | | behind | left | heading |
  |---|---|---|---|
  | map (follower's own report) | 0.29 m | 0.32 m | 23.5 deg clockwise |
  | operator, tape and arrow | ~0.30 m | ~0.30 m | ~15 deg clockwise |

  **First physical check of a whole route: position agrees to a few cm.** Heading differs by
  ~8 deg, the size of the known chest-vs-feet / hand-placement gap (9 deg between two
  placements on the c1 tape).
- **The align, not the walk, caused most of the 0.44 m.** The walk ended 0.31 m from home. The
  in-place turn of ~105 deg then moved the turning centre ~0.4 m (0.59 m from home when the
  command stopped), and settling left it at 0.44 m. C4's 38 deg align moved it ~0.2 m sideways.
  **In-place turns are not in place.**
- **The align stops too early:** command off with 33 deg to go (lead = rate x 0.7 s at ~0.8
  rad/s), then 10 deg carry-on: 23.5 deg short. C4: 25 deg to go, 16 deg carry-on, 8 deg short.
  The early stop was chosen for TURN (an overshoot there re-turns and oscillates); an align
  overshoot has no such cost.
- **Why the align ends short, from the raw (unfiltered) map heading:** when the command stopped,
  the raw chest heading was already ~21-24 deg ahead of the follower's 0.6 s filtered heading.
  The chest then swung BACK 7-12 deg as the robot settled (C5 rerun: raw -19 -> -31 deg; C4:
  34 -> ~20-27 deg). So the filtered heading moved only 10-16 deg after the stop.

## Follower v3 (2026-10-23): approach point + align cut-off (operator approved both)

**Approach point.** With `--align-final`, the route gets `<name>-approach`, 1.0 m behind the
last waypoint along its saved heading (`follower_core.with_approach`). The robot stops there,
turns (from standing), and walks the last metre straight in, so it arrives already facing
about the right way and the align stays small.
- **Skipped** when the final leg already runs within 20 deg of the saved heading, or when the
  robot is already at the waypoint (it then aligns on the spot).
- **The extra leg** goes through preflight's 10 m check and is shown by
  `plan --align-final`. For C5, the leg c1 -> home-approach passes ~0.57 m from home.
- **The operator confirmed** the space 1 m behind the home tape is clear (2026-10-23). Every
  other waypoint needs the same check before `--align-final` is used on it.
- `plan --from home c1 home --align-final`:
  `c1 3.10 m (turn 44 left)`, `home-approach 3.88 m (171 left)`, `home 1.00 m (145 left)`, then
  "arrives about in line".

**Align cut-off: a fixed 15 deg** (`align_stop_deg`) instead of TURN's
max(15 deg, rate x 0.7 s). From the two real aligns that should end about -1..+6 deg short.
The TURN cut-off is unchanged.

**Tests.**
- **Simulator:** gained `turn_drift`, metres moved per radian of in-place turning, sideways (C5
  measured ~0.2 m/rad). New scenarios:
  - C5 round trip + align, with no drift and with 0.25 m/rad to either side: true end 0.03-0.11
    m, heading within 15 deg;
  - final leg already in line (no approach);
  - already on the waypoint (turn only);
  - REFUSED when the approach leg is 10.5 m.
- **Random routes** now have 0-0.15 m/rad drift: 300 pass. True final heading over the 151 with
  align: median 4.5 deg, p95 12.5, max 32.1.
- **Unit checks** pin the 15 deg cut-off and the approach geometry.
- **Mutants:** 10 of 10 caught. They covered:
  - no approach;
  - approach in front;
  - skip test inverted;
  - preflight or run_route not using the approach;
  - align that never turns;
  - align cut-off 45 deg (survived the simulator alone: its release carries on ~20-40 deg, so
    the unit check was added) and 5 deg;
  - approach 0.5 m.
- **ROS end-to-end:** 25/25 (new: `plan ... --align-final` shows the approach, and `go a home
  --align-final` walks it).
- **The simulator disagrees with the robot on the align.** A pure standing align of 90 deg ends
  ~22 deg PAST in the sim (its in-place release carries on ~20 deg, from operator stick
  releases); the robot's two aligns ended SHORT (chest swing-back). That scenario is held to
  25 deg and the random routes to 35 deg. **The next run measures which is right.**

**C6 (2026-10-23): v3 on the C5 round trip. ABORTED at the approach point by the follower's
pose-jump stop. The cause is the LOCALIZER, not the follower.**
`go --from home c1 home --align-final`, bag `data/bags/follow_c_07`, log
`results/stagec/follow_20261023_115141_68995.*`.
- **Legs:** c1 0.10 m. Leg 2 walked back past home (operator: "about 0.6 away with the tape on
  its left", as planned) and stopped 0.29 m from home-approach.
- **The abort:** leg 3 began its in-place turn (+167 deg). 0.9 s in: `pose jumped 0.30 m / 22.5
  deg in one update`, then zeros and `stopped`. The operator saw stand -> walk -> stand.
- **Which estimator jumped:** at 11:52:09.71 the map pose moved 0.257 m / +22.5 deg in 0.1 s.
  Point-LIO moved 0.008 m / +9.2 deg, leg odometry +8.3 deg. The localizer's correction
  (`jump 0.254 m`, accepted) did it.
- **The map pose had DRIFTED before the snap.** The map<-odometry yaw correction (localizer
  heading minus Point-LIO heading):
  - -6.9 deg at the start and -5.3..-5.6 deg through leg 1 and the stand at c1;
  - then on the walk back: -9.0 (18 s), -11.6 (20 s), -16.4 (22 s), -22.7 deg (24.8 s, standing
    at the approach point, facing -172 deg);
  - then, during the turn toward the office, -14.4 and **-1.2 deg in one step**.
- **The localizer was the one that was wrong.**
  - Over the same stretches, Point-LIO and leg odometry (different IMUs, independent of the map)
    agree on every heading change to within +-4 deg. So the map pose rotated ~17 deg against
    both.
  - ICP's fit got worse during the drift: refine 0.0035 on leg 1, 0.009-0.014 on the way back.
    It got better after the snap: 0.006 -> 0.0045.
  - Every ICP correction was ACCEPTED (124/124). The localizer's own gates did not see it; the
    follower's 15 deg step check did.
- **The C5 rerun had a smaller version:** a correction of -8.2 deg on the way back, +5.4 deg
  during the align, -5.7 deg after. So part of C5's "the align moved it ~0.4 m" may be this.
  Over the align window, the turning centre moved 0.16 m by leg odometry, 0.35 m by Point-LIO
  and 0.24 m by the map.
- **When it happens:** the robot faces back toward and past home (headings about -145 to
  -172 deg), with the office behind it. Not seen facing into the office. Why is not known:
  map coverage of that direction is a candidate, untested. A quick look at map01 near home
  was inconclusive (its densest layer there is the ceiling); it needs a proper replay.
- **Safety:** the stop worked as designed, the first time it fired on the robot.

**C6 cause, from an offline replay (2026-10-23): something new behind home that map01 does not
contain.**
- **Method.** Deterministic Point-LIO (`RECORD_CLOUDS=1 run_point_lio_det.sh`) on follow_c_07,
  follow_c_06 and follow_c_03, then `localizer_offline --local 0,0,0,0`, all under
  `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93`. Outputs: `results/c6drift_*`. Converted bags:
  `data/bags/follow_c_0{3,6,7}_plio`, ~4.5 GB, a regenerable cache.
- **Reproduced offline.** The C6 correction went -6.8 -> -19.6 deg on the return, then snapped
  (0.227 m / 12.5 deg, accepted). Live it was -6.9 -> -22.7, snap 0.254 m. C5 rerun: mild
  in both. C4: clean in both.
- **A new straight surface** from map (-1.89, 0.08) to (0.27, -3.02): ~3.8 m long, ~1.5 m from
  home, floor to ~2.7 m where seen, ~0.5 m in front of the mapped wall behind home.
  - test_walk_01 (10-14), loc_walk_01 (10-15) and shadow_walk_01 (10-21) see only the mapped
    wall there; the C5 rerun and C6 (10-23) see the new surface.
  - Chest-height returns on the line vs 0.1-0.9 m behind it: test_walk_01 568 vs 5268,
    map01 359 vs 1697, C6 1440 vs 760, C5 rerun 1235 vs 1085.
  - So it appeared between 10-21 and 10-23 11:16. **What it is: unknown, ask the operator.**
- **Why the localizer could not see it.** ICP drags the unmapped surface onto the old wall
  behind it, and that WRONG pose fits the map BETTER.
  - At 24.3 s: fitness 0.0121 and 93 % inliers, against 0.0216 and 86 % for the leg-1 offset
    held constant.
  - So every gate passed: 124/124 live, 140/140 offline.
  - The error grows with the share of the scan that is on the new surface:
    - 6-10 % -> 0.10-0.18 m;
    - 21-36 % -> 0.57-0.61 m;
    - 40-43 % -> 0.64-0.72 m.
  - The scan also shrinks to 180-250 points at ~1.1 m as the robot nears the surface.
- **The snap did not fix it.** Against Point-LIO propagated from the home fix (leg odometry
  agrees to 0.12 m): heading error about -12 deg before the snap, +8..+10 after, and position
  error 0.58-0.67 m from 24 s on, almost all of it ACROSS the new surface.
- **Fixes tested offline, one at a time:**
  - **No config change fixes C6.** lock_z off, accum_scans 10 or 30, refine threshold 0.008
    (needs 9 rejections in a row), iterations x4: every one ends C6 at the same wrong offset
    (0.65-0.70 m).
  - **The map does.** map01 plus the new surface taken from the OTHER run (C5 into C6, C6 into
    C5): C6 0.37 m / 4.6 deg max (the rest is ALONG the surface, a one-wall sliding
    degeneracy, HYPOTHESIS), C5 0.10 m / 1.5 deg, C4 unchanged.
  - Caveat: the band that selects the surface points was fitted on C6 data. A proxy for a
    re-map, not a pgo re-map.
- **Also measured:** `accum_scans: 30` helped C5 (0.52 -> 0.29 m) and C4 (0.15 -> 0.10 m). Revisit
  it after the map is fixed.
- **Open design gap (HYPOTHESIS, nothing built).** A confidently wrong match drifts slowly and
  silently. Two candidate guards in the localizer:
  - reject corrections that move the map<-odom offset faster than odometry can drift (C6 drift
    was <= 0.12 m over the run); repeated rejections would then trip the follower's
    8-rejection stop;
  - flag views that are too sparse or dominated by one plane.
- **Scope:** the problem is facing back past home. Routes facing into the office (C1-C4, C7)
  do not look at the new surface.

**C7 (2026-10-23): v3 approach point into the office, COMPLETED.**
`go --from home c1 --align-final`, bag `data/bags/follow_c_08`, log
`results/stagec/follow_20261023_145827_199518.*`.
- **Legs.** c1-approach 0.14 m off. Then a turn of -78 deg (it arrived facing 70 deg, not along
  the leg) and a 0.89 m walk in. **c1 0.15 m** (0.14 short, 0.05 right).
- **No final turn was needed:** it arrived within the 15 deg cut-off. **Final heading 9.2 deg
  off c1's saved heading**; C1 and C4 (no approach) ended 40-49 deg off.
- **Clean otherwise.** The map<-odometry correction stayed between -3.5 and -7.6 deg, Point-LIO
  and leg odometry agreed within 2.4 deg, 0 rejections, no stick input, no loop stall.
- **No tape check.** The c1 tape is gone; the operator recalls it ended "extremely near where
  c1 was". Next: a new taped waypoint for a measured check.

**The C6 object, per the operator:** "just a flat piece of banner resting against the glass
wall ... sticking to the wall like a poster". Removed on 2026-10-23 after C8.
- That fits the ~0.5 m offset: glass is largely transparent to LiDAR, so map01's "wall" there
  is likely what stood behind the glass, and the banner made the glass line visible.
- HYPOTHESIS, consistent with the data; the glass transparency is not measured.
- **Lesson:** a flat, harmless change to a transparent wall can move the localizer by 0.6 m.

**C8 (2026-10-23): new taped waypoint t1, `go --from home t1 --align-final`, COMPLETED.
Operator: "it went right on spot at t1, like exact the same as i saved the position".**
Bag `data/bags/follow_c_09`, log `results/stagec/follow_20261023_151422_212967.*`.
- **t1:** marked 15:10:08 at (-1.218, 4.312), heading 140.15 deg, z +0.10. It lies toward the
  far end; leg 1 passed 0.16 m from `seating_guest` (operator: clear).
- **Leg 1 (4.0 m).** The 95 deg turn stopped 39 deg short (fast turn, rate x 0.7 s lead), and
  steering finished it. Up to 0.52 m off the line. The approach point was reached 0.27 m off
  (0.26 right).
- **Leg 2 (1.15 m).** Because of that offset, it ran ~15 deg off the arrow. One re-turn at
  0.68 m; it arrived facing -173 deg. The final turn (-47 deg needed) stopped 12 deg short;
  final heading 148 deg.
- **t1 by the map: 0.14 m (0.14 short, 0.02 left), heading 7.4 deg off.** By tape: "exact".
- **Clean.** The map<-odometry correction stayed within +-2 deg. Point-LIO vs leg odometry
  within 5 deg per segment. 0 rejections, no stick input, no loop stall.

**C9 (2026-10-23): C6 again, banner removed: COMPLETED, "very good".**
`go --from home c1 home --align-final`, bag `data/bags/follow_c_10`, log
`results/stagec/follow_20261023_153248_228080.*`.
- **Legs.** c1 0.04 m. home-approach 0.24 m off (0.22 right). The 120 deg turn there, then
  1.07 m straight in. It arrived within the align cut-off, so no final turn.
- **Home vs tape:**

  | | behind | sideways | heading |
  |---|---|---|---|
  | map (arrow frame) | 0.12 m | 0.15 m left | 7.1 deg clockwise |
  | operator | right foot 8 cm, left foot 6 cm | ~15 cm left | 5-10 deg clockwise |
  | C5 (v2, no approach), tape | ~0.30 m | ~0.30 m left | ~15 deg clockwise |

- **The localizer still wobbles facing the glass wall behind home**, banner or not. The
  map<-odometry yaw correction went -6.1 (21 s) -> **-16.3 (23 s)** -> -2.4 deg (26 s), while
  Point-LIO and leg odometry agreed within 2 deg. It recovered before the approach point:
  -3.4..-8 deg afterwards. 0 rejections.
  - Milder than C6 (no snap over 15 deg), but the same place.
  - HYPOTHESIS: the glass, whose map "wall" is whatever stood behind it.
  - Operator HYPOTHESIS: sunlight through the glass by time of day (high floor) changes what
    the LiDAR returns there. Times so far: C5 rerun 11:17 (wobble ~+-7 deg), C6 11:52 (drift
    17 deg, with the banner), C9 15:33 (wobble 10 deg). Too few to tell; not tested.
- **Map vs tape agree on all three numbers** (sideways 15 vs 15 cm, behind 12 vs 6-8 cm,
  heading 7 vs 5-10 deg), as in C5. The follower's own arrival report is trustworthy here.

**Where stage C ends (2026-10-23).** In the office, the follower does single legs, multi-leg
routes, round trips, and the approach + final align.
- Every arrival into the office is within 0.22 m by the map.
- The tape agrees with the map at home (C5, C9) and at t1 (C8).
- Known weak spot: localisation facing the glass wall behind home.

## Localizer drift guard (2026-10-23): built and validated offline; DEPLOYED 2026-11-05

**Deployed 2026-11-05** (operator approved). `guard_enable: true`, `deploy_nav_robot.sh` built
it on soc1 (1 min 16 s). Verified on soc1:
- the config `live_slam.sh` passes (`nav_src/x2_nav/config/localizer_x2.yaml`) has the guard on;
- the new `localizer_live` binary carries the guard strings;
- `maps/map01.pcd` is unchanged (sha1 e471291933d4), so the waypoints stay valid.

Live validation run: pending (README "Next").

ICP can be confidently wrong (C6: fitness got better on the wrong pose, 124/124 accepted).
The guard is in `Tracker::step` (`nav_src/x2_nav/src/reloc_core.hpp`), so localizer_offline and
localizer_live run the same code. The live node, fed C6's replay over isolated DDS, gave
output byte-identical to offline.

**The check.** After ICP succeeds, the proposed correction is compared with EVERY correction
accepted in the last `guard_window` (5) attempts; at startup the search result is the only
one. It is measured on the current odometry pose:
- map-pose shift <= 0.45 m + 0.05 m per m of odometry path since that correction;
- correction yaw <= 4.5 deg + 0.5 deg/m + 0.05 x odometry rotation (deg) since then.

If either fails, the attempt is REJECTED and the old correction is kept. Comparing against
several recent references, not just the last, is what catches slow drift: each small step
passes against its predecessor but not against corrections a few seconds older.

**Reporting.** The live status line still reads `last REJECTED` (the follower counts it, stop
after 8), followed by `guard REJECTED dev .. > budget .., guard total N`. `attempts.txt` gets 5
columns at the end, only with the guard on.

**Config.** In `config/localizer_x2.yaml`: `guard_enable` plus the 7 parameters above.
**`guard_enable: false` until the operator approves deploying it.** `deploy_nav_robot.sh`
copies this file, so `true` there means the guard is live on the next deploy.

**Results, offline replays of every follower and walk bag** (`results/guard_*`; error vs
Point-LIO propagated from the home fix, cross-checked with leg odometry):

| run | guard rejections (longest run) | map error max, off -> on |
|---|---|---|
| C6 (banner) | 43 (39) | 0.66 -> 0.41 m |
| C5 rerun | 2 (2) | 0.52 -> 0.24 m |
| C9 | 2 (1) | 0.39 -> 0.28 m (leg proxy 0.31 -> 0.32 m) |
| loc_walk_01 | 1 (1) | 0.40 -> 0.37 m |
| shadow_walk_01 | 11 (3) | 0.48 -> 0.41 m (already has 52 ICP failures in a row without the guard) |
| C4, C7, C8, test_walk_01 | 0 | identical |

- **Guard off = bit-identical** to the pre-guard code on 7 baselines; re-checked on C6.
- **C6 with the guard:** first rejection at 21.3 s (error already 0.29 m); 8 in a row at
  33.3 s (0.41 m). It also REJECTS the 13 deg snap that tripped the follower's pose-jump stop at
  26.7 s live. So the stop would come later, at 33.3 s instead of 26.7 s, but with the error
  held at ~0.4 m instead of 0.6+.
- **Margin is thin.** C6 is stopped for guard_yaw_deg 3.5-5.5, not at 6.0 or more; clean runs
  get runs of 3+ at 3.0 or less. One failure example.
- **Risks:**
  - a slower drift (< ~1 deg/s) or one during turning would pass;
  - a CORRECT large correction after a real Point-LIO slip is also rejected, and the localizer
    stays stuck until restarted (the follower then stops after 8; a safe failure);
  - HYPOTHESIS: the follower's own fast in-place turns could give short rejection runs (seen
    up to 3 after operator turns).
- Caches made for this: `data/bags/follow_c_0{3,6,7,8,9}_plio`, `follow_c_10_plio`
  (regenerable; all `*_plio` together are 27 GB).

**Next, agreed with the operator, in order:**
1. **Localizer drift guard**: deployed 2026-11-05. Next, a live validation run on the C9 route:
   it must not stop a good run, and the status line must show `guard ok ... guard total N`. It rejects corrections that
   move the map pose faster than the odometry can drift. It must catch C6 early, not stop C9,
   and be bit-identical when disabled. Results go to the operator before any deploy.
2. **Corridor.** map01 does not cover it:
   - the mapping walk went only ~2.2 m past the office door (35 s of 267 s);
   - loc_walk_01 had 7 ICP rejections in a row just past the door (the follower stops at 8).
   - So: a new mapping walk office -> door -> corridor -> back (operator-driven) -> map02 built
     and checked offline -> a separate test walk relocalised in the corridor -> deploy map02 and
     re-mark ALL waypoints (they are tied to map01's sha1) -> a shadow run of the corridor route
     -> follower runs, the door crossing first, legs <= 10 m.
   - **To ask the operator first:** the corridor's length and shape; whether the office door
     has a threshold (an old note mentions a 3-4 cm one causing a balance recovery); whether
     office WiFi reaches the corridor.
- No stick input, no loop stall; the two 4 s gaps are the stand-and-measure pauses.

**Recorder: "required topic ... is not published" right after "point cloud publisher
present" (2026-10-23, fixed).** The preflight retried `ros2 topic list` only when it came back
EMPTY. One pass came back PARTIAL (no cloud topic), while the separate `topic info` probe saw
the publisher. Each pass does its own DDS discovery (DO NOT #11). Now it merges up to 4
passes until every core topic is present.
- Tested with a fake `ros2` (partial, then full: stops at pass 2; always partial: 4 passes,
  then the error) and on soc1 (149 topics, all core, 1 pass).
- A first version had backquotes in a comment inside the unquoted heredoc. They would have
  run `topic info` on the laptop; rendering the heredoc caught it.
- The failed start also stops live SLAM, by design. A name that was already fetched gives
  "already exists": `follow_c_05` (56 s from 10:56:31, no follower run) is kept.

# What to record next

The limitation is **geometry, not duration**. More minutes in the same room gives the
same weak constraints.

Measured: the E1R is **122.8 deg x 89.1 deg forward-facing**, median range **3.40 m**,
in a 5.4 x 5.4 m space. The failure mode is a large flat surface filling the FOV: one
dominant plane constrains its own normal and little else, leaving translation along
the surface and yaw weakly observable.

**Most useful next recording — one loop, 3-5 minutes:**

1. **office -> corridor -> back to start.** Varied geometry, real distance, and a
   genuine loop closure over a longer baseline than the current 5.4 m room.
2. **Keep structure in view.** Desks, chairs, doorways, corners, boxes. Clutter helps
   LIO; a clean empty room hurts it.
3. **Avoid long stretches facing a blank wall**, and especially avoid turning in place
   while facing one — that is the degenerate case.
4. If the corridor is long and bare, **a single there-and-back** beats looping inside it.

**On corridors:** expect them to be *harder*, not easier. Two long parallel walls leave
motion along the corridor axis weakly observable, and the classic symptom is drift that
stretches the trajectory lengthwise. Worth recording precisely because it tests drift
over distance — but it is a harder case, not a fix for the current one.

Record with `./record_walk.sh -n office_corridor_loop_01`.

# Safety notes

- The robot's motors are **torque-enabled and damped**, not free. Anything that
  stops or restarts motion-control modules can cause physical movement. All recon to
  date has been strictly read-only for exactly this reason.
- Keep our work out of `/agibot/` (vendor-managed, and OTA-updated). Prefer
  `/home/agi/` or `/data`.
- No vendor file has been modified. The only changes made anywhere are an SSH
  `authorized_keys` entry on each panel and a local `~/.ssh/config` on the dev laptop.
