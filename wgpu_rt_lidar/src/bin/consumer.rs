// Copyright (C) 2025 Arjo Chakravarty, Shashank Rao
// Licensed under the Apache License, Version 2.0

//! Standalone RT LiDAR/Depth Camera Consumer
//!
//! This binary subscribes to Zenoh topics for scene updates from the Gazebo
//! simulation plugin and performs GPU-accelerated ray tracing rendering.

use std::collections::HashMap;
use std::time::Instant;

use glam::{Affine3A, Mat3A, Mat4, Quat, Vec3A};
use tokio::sync::mpsc;

use wgpu_rt_lidar::depth_camera::DepthCamera;
use wgpu_rt_lidar::lidar::Lidar;
use wgpu_rt_lidar::utils::get_raytracing_gpu;
use wgpu_rt_lidar::{AssetMesh, Instance, RayTraceScene, Vertex};
use wgpu_rt_lidar::generated::scene_generated::scene;

/// Configuration for the consumer
#[derive(Clone)]
struct ConsumerConfig {
    /// Key expression for scene initialization
    scene_init_key: String,
    /// Key expression for scene updates
    scene_update_key: String,
    /// Key expression for scene commands
    scene_command_key: String,
    /// Key expression for rendered depth frames (consumer -> plugin)
    depth_result_key: String,
    /// Key expression for rendered lidar frames (consumer -> plugin)
    lidar_result_key: String,
    /// Enable shared memory
    use_shm: bool,
}

impl Default for ConsumerConfig {
    fn default() -> Self {
        Self {
            scene_init_key: "rt_lidar/scene/init".to_string(),
            scene_update_key: "rt_lidar/scene/update".to_string(),
            scene_command_key: "rt_lidar/scene/command".to_string(),
            depth_result_key: "rt_lidar/render/depth".to_string(),
            lidar_result_key: "rt_lidar/render/lidar".to_string(),
            use_shm: true,
        }
    }
}

/// Depth camera instance
struct DepthCameraInstance {
    camera: DepthCamera,
    #[allow(dead_code)]
    topic_name: String,
    #[allow(dead_code)]
    frame_id: String,
}

/// LiDAR instance
struct LidarInstance {
    lidar: Lidar,
    #[allow(dead_code)]
    topic_name: String,
    #[allow(dead_code)]
    frame_id: String,
}

/// Scene state managed by the consumer
struct SceneState {
    /// The ray trace scene (TLAS/BLAS)
    scene: Option<RayTraceScene>,
    /// Mesh assets
    assets: Vec<AssetMesh>,
    /// Scene instances
    instances: Vec<Instance>,
    /// Depth cameras by entity ID
    depth_cameras: HashMap<u64, DepthCameraInstance>,
    /// LiDARs by entity ID
    lidars: HashMap<u64, LidarInstance>,
    /// Entity ID to instance index mapping
    entity_to_instance: HashMap<u64, usize>,
    /// Frame counter for latency tracking
    frame_count: u64,
    /// Total render time for averaging
    total_render_time_us: u64,
    /// Total isolated GPU render time for averaging
    total_gpu_render_time_us: u64,
    /// Total non-render overhead (serialization/publish/bookkeeping)
    total_overhead_time_us: u64,
    /// Reusable FlatBufferBuilder (avoids per-frame allocation)
    fbb: flatbuffers::FlatBufferBuilder<'static>,
    /// Pre-allocated depth_mm buffer
    depth_mm_buf: Vec<u16>,
}

impl SceneState {
    fn new() -> Self {
        Self {
            scene: None,
            assets: Vec::new(),
            instances: Vec::new(),
            depth_cameras: HashMap::new(),
            lidars: HashMap::new(),
            entity_to_instance: HashMap::new(),
            frame_count: 0,
            total_render_time_us: 0,
            total_gpu_render_time_us: 0,
            total_overhead_time_us: 0,
            fbb: flatbuffers::FlatBufferBuilder::with_capacity(256 * 1024),
            depth_mm_buf: Vec::with_capacity(256 * 256),
        }
    }
}

/// Convert FlatBuffers vertex array to wgpu_rt_lidar Vertex
#[inline]
fn convert_vertices(vertices: flatbuffers::Vector<'_, scene::Vertex>) -> Vec<Vertex> {
    vertices
        .iter()
        .map(|v| wgpu_rt_lidar::vertex([v.x(), v.y(), v.z()]))
        .collect()
}

/// Convert position and rotation to Affine3A transform
#[inline]
fn pose_to_affine(pos: &scene::Vec3, rot: &scene::Quat) -> Affine3A {
    Affine3A {
        matrix3: Mat3A::from_quat(Quat::from_xyzw(rot.x(), rot.y(), rot.z(), rot.w())),
        translation: Vec3A::new(pos.x(), pos.y(), pos.z()),
    }
}

/// Convert position and rotation to Mat4 view matrix
#[inline]
fn pose_to_view_matrix(pos: &scene::Vec3, rot: &scene::Quat) -> Mat4 {
    Mat4::from_translation(glam::Vec3::new(pos.x(), pos.y(), pos.z()))
        * Mat4::from_quat(Quat::from_xyzw(rot.x(), rot.y(), rot.z(), rot.w()))
}

/// Process scene initialization message
async fn process_scene_init(
    state: &mut SceneState,
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    data: &[u8],
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    // Parse using flatbuffers::root
    let scene_init = flatbuffers::root::<scene::SceneInit>(data)
        .map_err(|e| format!("Failed to parse SceneInit: {:?}", e))?;

    println!("Processing scene init...");

    // Clear existing state (including sensors — they get re-created from the init message)
    state.assets.clear();
    state.instances.clear();
    state.entity_to_instance.clear();
    state.depth_cameras.clear();
    state.lidars.clear();

    // Process meshes
    if let Some(meshes) = scene_init.meshes() {
        for mesh in meshes {
            // vertices() returns Option<&[Vertex]> directly - zero-copy access
            let indices: Vec<u16> = mesh.indices()
                .map(|i| i.iter().collect())
                .unwrap_or_default();

            let vertex_vec = mesh.vertices()
                .map(|v| convert_vertices(v))
                .unwrap_or_default();

            state.assets.push(AssetMesh {
                vertex_buf: vertex_vec,
                index_buf: indices,
            });
        }
    }

    // Process instances
    if let Some(instances) = scene_init.instances() {
        for (idx, inst) in instances.iter().enumerate() {
            let pos = inst.position().unwrap();
            let rot = inst.rotation().unwrap();

            state.instances.push(Instance {
                asset_mesh_index: inst.asset_mesh_index() as usize,
                transform: pose_to_affine(pos, rot),
            });

            state.entity_to_instance.insert(inst.entity_id(), idx);
        }
    }

    // Build the ray trace scene
    if !state.assets.is_empty() && !state.instances.is_empty() {
        state.scene = Some(
            RayTraceScene::new(device, queue, &state.assets, &state.instances).await,
        );
        println!(
            "Scene built: {} meshes, {} instances",
            state.assets.len(),
            state.instances.len()
        );
    }

    // Process depth cameras
    if let Some(cameras) = scene_init.depth_cameras() {
        for cam in cameras {
            let camera = DepthCamera::new(
                device,
                cam.width(),
                cam.height(),
                cam.horizontal_fov(),
                cam.far_clip(),
            )
            .await;

            state.depth_cameras.insert(
                cam.entity_id(),
                DepthCameraInstance {
                    camera,
                    topic_name: cam.topic_name().unwrap_or("").to_string(),
                    frame_id: cam.parent_frame_id().unwrap_or("").to_string(),
                },
            );
            println!("Created depth camera for entity {}", cam.entity_id());
        }
    }

    // Process LiDARs
    if let Some(lidars) = scene_init.lidars() {
        for lid in lidars {
            let beams = generate_lidar_beams(
                lid.num_lasers(),
                lid.num_steps(),
                lid.min_vertical_angle(),
                lid.max_vertical_angle(),
                lid.step_vertical_angle(),
                lid.min_horizontal_angle(),
                lid.step_horizontal_angle(),
            );

            let lidar = Lidar::new(device, beams).await;

            state.lidars.insert(
                lid.entity_id(),
                LidarInstance {
                    lidar,
                    topic_name: lid.topic_name().unwrap_or("").to_string(),
                    frame_id: lid.parent_frame_id().unwrap_or("").to_string(),
                },
            );
            println!("Created LiDAR for entity {}", lid.entity_id());
        }
    }

    Ok(())
}

/// Generate LiDAR beam directions
fn generate_lidar_beams(
    num_lasers: u32,
    num_steps: u32,
    min_vertical: f32,
    _max_vertical: f32,
    step_vertical: f32,
    min_horizontal: f32,
    step_horizontal: f32,
) -> Vec<glam::Vec3> {
    let mut directions = Vec::with_capacity((num_lasers * num_steps) as usize);
    
    for i in 0..num_lasers {
        let vertical_angle = min_vertical + i as f32 * step_vertical;
        for j in 0..num_steps {
            let horizontal_angle = min_horizontal + j as f32 * step_horizontal;
            directions.push(glam::Vec3::new(
                vertical_angle.cos() * horizontal_angle.cos(),
                vertical_angle.cos() * horizontal_angle.sin(),
                vertical_angle.sin(),
            ));
        }
    }
    
    directions
}

/// Process scene update message
async fn process_scene_update(
    state: &mut SceneState,
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    depth_pub: &zenoh::pubsub::Publisher<'_>,
    lidar_pub: &zenoh::pubsub::Publisher<'_>,
    data: &[u8],
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let start = Instant::now();
    let mut gpu_render_time_us: u64 = 0;

    // Zero-copy parse
    let scene_update = scene::root_as_scene_update(data)?;
    let update_frame_id = scene_update.frame_id();

    // Update instance transforms
    if let Some(updates) = scene_update.entity_updates() {
        if let Some(rt_scene) = &mut state.scene {
            let mut instance_updates = Vec::with_capacity(updates.len());
            let mut indices = Vec::with_capacity(updates.len());

            for update in updates {
                let pos = update.position().unwrap();
                let rot = update.rotation().unwrap();
                let idx = update.instance_index() as usize;

                if idx < state.instances.len() {
                    state.instances[idx].transform = pose_to_affine(pos, rot);
                    instance_updates.push(state.instances[idx].clone());
                    indices.push(idx);
                }
            }

            // Update GPU transforms
            if let Err(e) = rt_scene.set_transform(device, &instance_updates, &indices).await {
                eprintln!("Failed to set transforms: {}", e);
            }
        }
    }

    // Process render requests
    if let Some(render_requests) = scene_update.render_requests() {
        for request in render_requests {
            let entity_id = request.entity_id();
            let pos = request.position().unwrap();
            let rot = request.rotation().unwrap();
            let view_matrix = pose_to_view_matrix(pos, rot);

            let sensor_type = request.sensor_type();
            if sensor_type == scene::SensorType::DepthCamera {
                if state.scene.is_some() && state.depth_cameras.contains_key(&entity_id) {
                    let rt_scene = state.scene.as_ref().unwrap();
                    let cam_instance = state.depth_cameras.get_mut(&entity_id).unwrap();
                    let depth_gpu_start = Instant::now();
                    let depth_data = cam_instance
                        .camera
                        .render_depth_camera(rt_scene, device, queue, view_matrix.inverse())
                        .await;
                    gpu_render_time_us += depth_gpu_start.elapsed().as_micros() as u64;

                    // Reuse pre-allocated depth_mm buffer
                    state.depth_mm_buf.clear();
                    state.depth_mm_buf.extend(depth_data.iter().map(|d| {
                        if d.is_finite() && *d > 0.0 {
                            (d * 1000.0).clamp(0.0, u16::MAX as f32) as u16
                        } else {
                            u16::MAX
                        }
                    }));

                    // Reuse FlatBufferBuilder
                    state.fbb.reset();
                    let topic = state.fbb.create_string(&cam_instance.topic_name);
                    let frame_id_str = state.fbb.create_string(&cam_instance.frame_id);
                    let data_vec = state.fbb.create_vector(&state.depth_mm_buf);

                    let msg = scene::DepthFrame::create(
                        &mut state.fbb,
                        &scene::DepthFrameArgs {
                            entity_id,
                            sim_time_sec: scene_update.sim_time_sec(),
                            sim_time_nsec: scene_update.sim_time_nsec(),
                            topic_name: Some(topic),
                            parent_frame_id: Some(frame_id_str),
                            width: cam_instance.camera.width(),
                            height: cam_instance.camera.height(),
                            data_mm: Some(data_vec),
                            frame_id: update_frame_id,
                        },
                    );
                    state.fbb.finish(msg, None);

                    // Publish via pre-declared publisher (cached key resolution)
                    depth_pub.put(zenoh::bytes::ZBytes::from(
                        state.fbb.finished_data().to_vec()
                    )).await?;
                }
            } else if sensor_type == scene::SensorType::Lidar {
                if state.scene.is_some() && state.lidars.contains_key(&entity_id) {
                    let rt_scene = state.scene.as_ref().unwrap();
                    let lidar_instance = state.lidars.get_mut(&entity_id).unwrap();
                    let lidar_pose = Affine3A::from_mat4(view_matrix);
                    let lidar_gpu_start = Instant::now();
                    let point_cloud = lidar_instance
                        .lidar
                        .render_lidar_pointcloud(rt_scene, device, queue, &lidar_pose)
                        .await;
                    gpu_render_time_us += lidar_gpu_start.elapsed().as_micros() as u64;

                    // Reuse FlatBufferBuilder
                    state.fbb.reset();
                    let topic = state.fbb.create_string(&lidar_instance.topic_name);
                    let frame_id_str = state.fbb.create_string(&lidar_instance.frame_id);
                    let points = state.fbb.create_vector(&point_cloud);

                    let msg = scene::LidarFrame::create(
                        &mut state.fbb,
                        &scene::LidarFrameArgs {
                            entity_id,
                            sim_time_sec: scene_update.sim_time_sec(),
                            sim_time_nsec: scene_update.sim_time_nsec(),
                            topic_name: Some(topic),
                            parent_frame_id: Some(frame_id_str),
                            points_xyzi: Some(points),
                            frame_id: update_frame_id,
                        },
                    );
                    state.fbb.finish(msg, None);

                    lidar_pub.put(zenoh::bytes::ZBytes::from(
                        state.fbb.finished_data().to_vec()
                    )).await?;
                }
            }
        }
    }

    let elapsed = start.elapsed();
    let total_us = elapsed.as_micros() as u64;
    let overhead_us = total_us.saturating_sub(gpu_render_time_us);

    state.frame_count += 1;
    state.total_render_time_us += total_us;
    state.total_gpu_render_time_us += gpu_render_time_us;
    state.total_overhead_time_us += overhead_us;

    // Log performance every 100 frames
    if state.frame_count % 100 == 0 {
        let avg_total = state.total_render_time_us as f64 / state.frame_count as f64;
        let avg_gpu = state.total_gpu_render_time_us as f64 / state.frame_count as f64;
        let avg_overhead = state.total_overhead_time_us as f64 / state.frame_count as f64;
        println!(
            "Frame {}: total {:.0}us ({:.2}ms) | gpu {:.0}us ({:.2}ms) | overhead {:.0}us ({:.2}ms) | avg_total={:.2}ms avg_gpu={:.2}ms avg_overhead={:.2}ms",
            update_frame_id,
            total_us,
            total_us as f64 / 1000.0,
            gpu_render_time_us,
            gpu_render_time_us as f64 / 1000.0,
            overhead_us,
            overhead_us as f64 / 1000.0,
            avg_total / 1000.0,
            avg_gpu / 1000.0,
            avg_overhead / 1000.0
        );
    }

    Ok(())
}

/// Process scene command message
async fn process_scene_command(
    state: &mut SceneState,
    _device: &wgpu::Device,
    _queue: &wgpu::Queue,
    data: &[u8],
) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let command = flatbuffers::root::<scene::SceneCommand>(data)
        .map_err(|e| format!("Failed to parse SceneCommand: {:?}", e))?;

    let cmd_type = command.command_type();
    if cmd_type == scene::SceneCommandType::RebuildScene {
        println!("Received rebuild scene command, waiting for new scene init...");
        state.scene = None;
    } else {
        println!("Unhandled command type: {:?}", cmd_type);
    }

    Ok(())
}

/// Message types for the processing channel
enum SceneMessage {
    Init(Vec<u8>),
    Update(Vec<u8>),
    Command(Vec<u8>),
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    println!("RT LiDAR Consumer starting...");

    // Initialize wgpu
    let instance = wgpu::Instance::default();
    let (adapter, device, queue) = get_raytracing_gpu(&instance).await;
    
    println!("GPU: {}", adapter.get_info().name);

    // Initialize Zenoh
    let config = ConsumerConfig::default();
    
    let zenoh_config = zenoh::Config::default();
    
    if config.use_shm {
        println!("Zenoh SHM transport enabled");
    }

    let session = zenoh::open(zenoh_config).await.map_err(|e| format!("Zenoh open error: {}", e))?;
    println!("Zenoh session opened");

    // Declare publishers once (avoids per-put key resolution overhead)
    let depth_publisher = session.declare_publisher(&config.depth_result_key)
        .await
        .map_err(|e| format!("Publisher error: {}", e))?;
    let lidar_publisher = session.declare_publisher(&config.lidar_result_key)
        .await
        .map_err(|e| format!("Publisher error: {}", e))?;
    println!("Declared result publishers");

    // Channel-based processing: eliminates RwLock contention + tokio::spawn overhead.
    // Unbounded: Init and Command messages are rare but critical and must never be dropped.
    // Updates arrive at sensor rate (~10Hz) and are naturally bounded by the publisher.
    let (tx, mut rx) = mpsc::unbounded_channel::<SceneMessage>();

    let tx_init = tx.clone();
    let tx_update = tx.clone();
    let tx_command = tx.clone();
    drop(tx); // Drop original so channel closes when all senders drop

    // Subscribe to scene init
    let init_key = config.scene_init_key.clone();
    let _sub_init = session
        .declare_subscriber(&init_key)
        .callback(move |sample| {
            let data = sample.payload().to_bytes().into_owned();
            let _ = tx_init.send(SceneMessage::Init(data));
        })
        .await
        .map_err(|e| format!("Subscribe error: {}", e))?;
    println!("Subscribed to {}", init_key);

    // Subscribe to scene updates
    let update_key = config.scene_update_key.clone();
    let _sub_update = session
        .declare_subscriber(&update_key)
        .callback(move |sample| {
            let data = sample.payload().to_bytes().into_owned();
            let _ = tx_update.send(SceneMessage::Update(data));
        })
        .await
        .map_err(|e| format!("Subscribe error: {}", e))?;
    println!("Subscribed to {}", update_key);

    // Subscribe to scene commands
    let command_key = config.scene_command_key.clone();
    let _sub_command = session
        .declare_subscriber(&command_key)
        .callback(move |sample| {
            let data = sample.payload().to_bytes().into_owned();
            let _ = tx_command.send(SceneMessage::Command(data));
        })
        .await
        .map_err(|e| format!("Subscribe error: {}", e))?;
    println!("Subscribed to {}", command_key);

    println!("Consumer ready, waiting for scene data...");

    // Single processing loop — no locks, no task spawning, pure sequential
    let mut state = SceneState::new();

    while let Some(msg) = rx.recv().await {
        match msg {
            SceneMessage::Init(data) => {
                if let Err(e) = process_scene_init(&mut state, &device, &queue, &data).await {
                    eprintln!("Error processing scene init: {}", e);
                }
            }
            SceneMessage::Update(data) => {
                // Drain channel to the latest Update — skip stale transforms.
                // Any Init/Command found along the way is processed immediately
                // so we never drop critical scene-change messages.
                let mut latest_update = data;
                let mut skipped = 0u32;
                while let Ok(next) = rx.try_recv() {
                    match next {
                        SceneMessage::Update(newer) => {
                            latest_update = newer;
                            skipped += 1;
                        }
                        SceneMessage::Init(init_data) => {
                            if let Err(e) = process_scene_init(&mut state, &device, &queue, &init_data).await {
                                eprintln!("Error processing scene init: {}", e);
                            }
                        }
                        SceneMessage::Command(cmd_data) => {
                            if let Err(e) = process_scene_command(&mut state, &device, &queue, &cmd_data).await {
                                eprintln!("Error processing scene command: {}", e);
                            }
                        }
                    }
                }
                if skipped > 0 {
                    println!("Skipped {} stale update(s)", skipped);
                }
                if let Err(e) = process_scene_update(
                    &mut state,
                    &device,
                    &queue,
                    &depth_publisher,
                    &lidar_publisher,
                    &latest_update,
                ).await {
                    eprintln!("Error processing scene update: {}", e);
                }
            }
            SceneMessage::Command(data) => {
                if let Err(e) = process_scene_command(&mut state, &device, &queue, &data).await {
                    eprintln!("Error processing scene command: {}", e);
                }
            }
        }
    }

    Ok(())
}