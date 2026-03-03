# bevy_rt_lidar (workspace)

This repository contains a split architecture for ray-traced sensors:

- `gz_wgpu_rt_lidar`: Gazebo Sim plugin (C++) that publishes scene/update data.
- `wgpu_rt_lidar`: Rust ray tracing backend + standalone consumer binary.
- `common/schema`: Shared FlatBuffers schema used by both sides.

The expected runtime model is **two processes**:

1. Gazebo plugin process (`gz sim`) produces scene and sensor render requests.
2. Rust consumer process (`rt_lidar_consumer`) renders and sends results back.

---

## 1) Prerequisites

Tested target environment: Linux + ROS 2 Jazzy + Gazebo Sim.

Required:

- ROS 2 Jazzy
- Gazebo Sim / `gz sim`
- Rust toolchain (`cargo`, `rustup`)
- `flatc` (FlatBuffers compiler)
- Zenoh C library + headers (`zenohc`, `zenoh.h`)
- GPU driver stack with ray tracing support (recommended)

Optional (for ROS topic bridge tests):

- `ros_gz_bridge`
- `rviz2`

---

## 2) Workspace layout

From repository root:

- `gz_wgpu_rt_lidar/`
- `wgpu_rt_lidar/`
- `common/schema/scene.fbs`

---

## 3) Build (clean test flow)

### 3.1 Build Rust backend

```bash
cd wgpu_rt_lidar
cargo check
cargo build --release --bin rt_lidar_consumer
```

Expected: build completes with no errors.

### 3.2 Build Gazebo plugin

```bash
cd ../gz_wgpu_rt_lidar
rosdep install --from-paths . --ignore-src -r -y
colcon build --packages-select gz_wgpu_rt_lidar
source install/setup.bash
```

Expected: `gz_wgpu_rt_lidar` finishes successfully.

---

## 4) Runtime test (core end-to-end)

Use **two terminals**.

### Terminal A: start Rust consumer

```bash
cd wgpu_rt_lidar
cargo run --release --bin rt_lidar_consumer
```

Expected logs include:

- `RT LiDAR Consumer starting...`
- `Zenoh session opened`
- `Subscribed to rt_lidar/scene/init`
- `Consumer ready, waiting for scene data...`

### Terminal B: start Gazebo world

```bash
cd gz_wgpu_rt_lidar
source install/setup.bash
gz sim examples/demo.sdf
```

Expected behavior:

- Gazebo starts world with custom sensors.
- Consumer receives scene init and prints scene/sensor creation logs.
- Gazebo logs round-trip info (`[RT] frame=... round-trip=...`).

---

## 5) ROS 2 bridge test

If `ros_gz_bridge` is installed:

```bash
cd gz_wgpu_rt_lidar
source install/setup.bash
ros2 launch gz_wgpu_rt_lidar demo_bridge.launch.py
```

In another terminal, verify topics:

```bash
ros2 topic list
ros2 topic hz /my_robot/camera/depth_image
ros2 topic hz /my_robot/lidar/points
```

Then visualize in RViz2 if desired.

> Note: `demo_bridge.launch.py` launches Gazebo + bridge nodes. The Rust consumer should still be running as a separate process.


