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

## 5) Functional test checklist

Run these checks after both processes are up:

1. **Scene initialization**
	- Consumer prints `Processing scene init...` and `Scene built: ...`.

2. **Depth + lidar output present**
	- Gazebo shows depth image topic activity.
	- Lidar point cloud topic is active.

3. **Dynamic scene changes**
	- Move or add/remove visual entities in world.
	- Verify consumer continues rendering updated geometry.

4. **Frame synchronization**
	- Gazebo reports completed frame round trips.
	- No repeated timeout warnings under normal load.

5. **Backpressure behavior**
	- If overloaded, consumer may log `Skipped N stale update(s)`.
	- This is expected: stale transform frames are dropped, newest frame is prioritized.

---

## 6) Optional ROS 2 bridge test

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

---

## 7) Performance test recipe

### 7.1 Quick benchmark capture

```bash
cd gz_wgpu_rt_lidar
source install/setup.bash
timeout 12s gz sim -s -r -v3 examples/demo.sdf > /tmp/gz_bench.log 2>&1 || true
```

And in consumer terminal, collect periodic timing logs.

### 7.2 Compare total vs isolated GPU time (Rust side)

Consumer logs include:

- `total ...`: full per-frame processing time
- `gpu ...`: isolated time inside GPU render calls
- `overhead ...`: packing/publish/bookkeeping time

Use these numbers to determine if bottleneck is GPU kernel time or IPC/serialization overhead.

---

## 8) Common issues and fixes

### Consumer not receiving scene data

- Ensure both processes are running.
- Ensure consumer started before or near Gazebo startup.
- Check key expressions are unchanged (`rt_lidar/scene/*`, `rt_lidar/render/*`).

### Very high render time

- Check consumer startup GPU line.
- If it reports `llvmpipe`, rendering is software fallback (slow).
- Install/use correct GPU driver and verify hardware acceleration.

### Gazebo plugin not found

- Re-run `source gz_wgpu_rt_lidar/install/setup.bash` in the same terminal.

### Bridge topics missing

- Confirm `ros_gz_bridge` installed.
- Confirm launch file is running and topic names match sensor config.

---

## 9) Minimal smoke test script (manual)

1. Build Rust + C++.
2. Start consumer.
3. Start `gz sim examples/demo.sdf`.
4. Confirm scene init and periodic frame logs on consumer.
5. Confirm round-trip logs on Gazebo side.
6. Stop both with `Ctrl+C`.

If all 6 pass, integration is healthy.
