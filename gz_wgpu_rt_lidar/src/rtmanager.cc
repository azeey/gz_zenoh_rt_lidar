/*
 * Copyright (C) 2025 Arjo Chakravarty, Shashank Rao
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/
#include "rtmanager.hh"

#include <string>
#include <unordered_set>

#include <gz/common/Console.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>

#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>

#include <gz/sim/Util.hh>

#include <sdf/Box.hh>
#include <sdf/Mesh.hh>
#include <sdf/Plane.hh>

namespace wgpu_sensor
{

//=============================================================================
RTManager::RTManager()
{
  this->zenoh_publisher_ = std::make_unique<ZenohPublisher>();
}

//=============================================================================
RTManager::~RTManager()
{
  if (this->zenoh_publisher_) {
    this->zenoh_publisher_->Shutdown();
  }
}

//=============================================================================
void RTManager::Initialize()
{
  gzmsg << "RTManager::Initialize()" << std::endl;
  ZenohConfig config;
  if (!this->zenoh_publisher_->Initialize(config)) {
    gzerr << "RTManager: Failed to initialize Zenoh publisher" << std::endl;
  }
}

//=============================================================================
bool RTManager::IsSceneInitialized() const
{
  return this->scene_initialized_;
}

//=============================================================================
void RTManager::QueueRenderJob(const RenderJob & _job)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  
  // Convert simulation time to nanoseconds
  auto sim_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
    _job.updateInfo.simTime);
  
  // Determine sensor type
  uint8_t sensor_type = 0;  // DepthCamera
  if (_job.sensor->Type() == rtsensor::RtSensor::SensorType::LIDAR) {
    sensor_type = 1;  // Lidar
  }

  this->pending_render_requests_.emplace_back(
    static_cast<uint64_t>(_job.entityId),
    sensor_type,
    _job.sensorWorldPose,
    sim_time,
    _job.parentFrameId
  );
}

//=============================================================================
void RTManager::BuildScene(const gz::sim::EntityComponentManager & _ecm)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  
  gzmsg << "RTManager: Building ray-tracing scene from world geometry." << std::endl;
  
  this->mesh_assets_.clear();
  this->instances_.clear();
  this->gz_entity_to_mesh_index_.clear();
  this->gz_entity_to_instance_index_.clear();
  
  uint32_t mesh_index = 0;
  uint32_t instance_index = 0;
  
  _ecm.Each<gz::sim::components::Visual, gz::sim::components::Geometry>(
    [this, &mesh_index, &instance_index, &_ecm](
      const gz::sim::Entity & entity, 
      const auto *,
      const auto *geometry)
  {
    auto geom = geometry->Data();
    auto mesh_data = this->convertSDFGeometryToMesh(geom);
    
    if (!mesh_data.vertices.empty()) {
      // Add mesh asset
      this->mesh_assets_.emplace_back(mesh_index, mesh_data.vertices, mesh_data.indices);
      this->gz_entity_to_mesh_index_[entity] = mesh_index;
      
      // Get pose and add instance
      auto pose = _ecm.Component<gz::sim::components::Pose>(entity);
      if (pose) {
        this->instances_.emplace_back(
          static_cast<uint64_t>(entity),
          instance_index,
          mesh_index,
          pose->Data()
        );
        this->gz_entity_to_instance_index_[entity] = instance_index;
        instance_index++;
      }
      
      mesh_index++;
    }
    return true;
  });
  
  // Publish scene initialization via Zenoh
  if (this->zenoh_publisher_ && this->zenoh_publisher_->IsConnected()) {
    this->zenoh_publisher_->PublishSceneInit(
      this->mesh_assets_,
      this->instances_,
      this->depth_cameras_,
      this->lidars_
    );
  }
  
  this->scene_initialized_ = true;
  this->frame_id_ = 0;
  
  gzmsg << "RTManager: Scene built successfully with " 
        << mesh_index << " meshes and " << instance_index << " instances." << std::endl;
}

//=============================================================================
std::pair<uint64_t, uint32_t> RTManager::UpdateTransforms(
    const gz::sim::EntityComponentManager & _ecm)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  
  if (!this->zenoh_publisher_ || !this->zenoh_publisher_->IsConnected()) {
    return {0, 0};
  }
  
  // Collect all entity updates
  std::vector<std::tuple<uint64_t, uint32_t, uint32_t, gz::math::Pose3d>> updates;
  
  _ecm.Each<gz::sim::components::Visual, gz::sim::components::Geometry>(
    [this, &updates, &_ecm](auto & entity, auto &&, auto &&)
  {
    auto pose = gz::sim::worldPose(entity, _ecm);
    
    auto instance_it = this->gz_entity_to_instance_index_.find(entity);
    auto mesh_it = this->gz_entity_to_mesh_index_.find(entity);
    
    if (instance_it != this->gz_entity_to_instance_index_.end() &&
        mesh_it != this->gz_entity_to_mesh_index_.end()) {
      updates.emplace_back(
        static_cast<uint64_t>(entity),
        instance_it->second,
        mesh_it->second,
        pose
      );
    }
    return true;
  });
  
  // Get current simulation time from the most recent render request
  std::chrono::nanoseconds sim_time(0);
  if (!this->pending_render_requests_.empty()) {
    sim_time = std::get<3>(this->pending_render_requests_.front());
  }
  
  // Publish scene update (also arms frame tracking before data goes on wire)
  uint64_t fid = this->frame_id_++;
  uint32_t expected = static_cast<uint32_t>(this->pending_render_requests_.size());

  this->zenoh_publisher_->PublishSceneUpdate(
    fid, expected, sim_time, updates, this->pending_render_requests_);

  this->pending_render_requests_.clear();
  return {fid, expected};
}

//=============================================================================
void RTManager::CreateSensorRenderer(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<rtsensor::RtSensor> &_sensor)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  
  if (_sensor->Type() == rtsensor::RtSensor::SensorType::CAMERA) {
    this->depth_cameras_.emplace_back(
      static_cast<uint64_t>(_entity),
      _sensor->TopicName(),
      "",  // parent_frame_id to be set later
      _sensor->config.camera.width,
      _sensor->config.camera.height,
      static_cast<float>(_sensor->config.camera.horizontalFov),
      static_cast<float>(_sensor->config.camera.nearClip),
      static_cast<float>(_sensor->config.camera.farClip)
    );
  } else if (_sensor->Type() == rtsensor::RtSensor::SensorType::LIDAR) {
    this->lidars_.emplace_back(
      static_cast<uint64_t>(_entity),
      _sensor->TopicName(),
      "",  // parent_frame_id to be set later
      _sensor->config.lidar.num_lasers,
      _sensor->config.lidar.num_steps,
      static_cast<float>(_sensor->config.lidar.min_vertical_angle),
      static_cast<float>(_sensor->config.lidar.max_vertical_angle),
      static_cast<float>(_sensor->config.lidar.step_vertical_angle),
      static_cast<float>(_sensor->config.lidar.min_horizontal_angle),
      static_cast<float>(_sensor->config.lidar.max_horizontal_angle),
      static_cast<float>(_sensor->config.lidar.step_horizontal_angle),
      static_cast<float>(_sensor->config.lidar.min_range),
      static_cast<float>(_sensor->config.lidar.max_range)
    );
  }
  
  gzmsg << "RTManager: Created sensor renderer for entity " << _entity << std::endl;
}

//=============================================================================
void RTManager::RemoveSensorRenderer(const gz::sim::Entity & _entity)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  
  // Remove depth camera if exists
  auto it = std::remove_if(this->depth_cameras_.begin(), this->depth_cameras_.end(),
    [_entity](const auto& cam) {
      return std::get<0>(cam) == static_cast<uint64_t>(_entity);
    });
  this->depth_cameras_.erase(it, this->depth_cameras_.end());
  
  // Remove lidar if exists
  auto lit = std::remove_if(this->lidars_.begin(), this->lidars_.end(),
    [_entity](const auto& lidar) {
      return std::get<0>(lidar) == static_cast<uint64_t>(_entity);
    });
  this->lidars_.erase(lit, this->lidars_.end());
}

//=============================================================================
RTManager::MeshData RTManager::convertSDFGeometryToMesh(const sdf::Geometry & geom)
{
  MeshData result;
  
  if (geom.Type() == sdf::GeometryType::BOX) {
    auto bmesh = geom.BoxShape();
    float hx = bmesh->Size().X() / 2;
    float hy = bmesh->Size().Y() / 2;
    float hz = bmesh->Size().Z() / 2;
    
    // TOP
    result.vertices.insert(result.vertices.end(), {-hx, -hy, hz});
    result.vertices.insert(result.vertices.end(), {hx, -hy, hz});
    result.vertices.insert(result.vertices.end(), {hx, hy, hz});
    result.vertices.insert(result.vertices.end(), {-hx, hy, hz});
    
    // BOTTOM
    result.vertices.insert(result.vertices.end(), {-hx, hy, -hz});
    result.vertices.insert(result.vertices.end(), {hx, hy, -hz});
    result.vertices.insert(result.vertices.end(), {hx, -hy, -hz});
    result.vertices.insert(result.vertices.end(), {-hx, -hy, -hz});
    
    // RIGHT
    result.vertices.insert(result.vertices.end(), {hx, -hy, -hz});
    result.vertices.insert(result.vertices.end(), {hx, hy, -hz});
    result.vertices.insert(result.vertices.end(), {hx, hy, hz});
    result.vertices.insert(result.vertices.end(), {hx, -hy, hz});
    
    // LEFT
    result.vertices.insert(result.vertices.end(), {-hx, -hy, hz});
    result.vertices.insert(result.vertices.end(), {-hx, hy, hz});
    result.vertices.insert(result.vertices.end(), {-hx, hy, -hz});
    result.vertices.insert(result.vertices.end(), {-hx, -hy, -hz});
    
    // FRONT
    result.vertices.insert(result.vertices.end(), {hx, hy, -hz});
    result.vertices.insert(result.vertices.end(), {-hx, hy, -hz});
    result.vertices.insert(result.vertices.end(), {-hx, hy, hz});
    result.vertices.insert(result.vertices.end(), {hx, hy, hz});
    
    // BACK
    result.vertices.insert(result.vertices.end(), {hx, -hy, hz});
    result.vertices.insert(result.vertices.end(), {-hx, -hy, hz});
    result.vertices.insert(result.vertices.end(), {-hx, -hy, -hz});
    result.vertices.insert(result.vertices.end(), {hx, -hy, -hz});
    
    result.indices = {
      0, 1, 2, 2, 3, 0,
      4, 5, 6, 6, 7, 4,
      8, 9, 10, 10, 11, 8,
      12, 13, 14, 14, 15, 12,
      16, 17, 18, 18, 19, 16,
      20, 21, 22, 22, 23, 20,
    };
    
  } else if (geom.Type() == sdf::GeometryType::PLANE) {
    auto pmesh = geom.PlaneShape();
    float hx = pmesh->Size().X() / 2;
    float hy = pmesh->Size().Y() / 2;
    
    result.vertices = {
      -hx, -hy, 0.0f,
      hx, -hy, 0.0f,
      hx, hy, 0.0f,
      -hx, hy, 0.0f
    };
    
    result.indices = {0, 1, 2, 2, 3, 0};
    
  } else if (geom.Type() == sdf::GeometryType::MESH) {
    auto mesh_shape = geom.MeshShape();
    const std::string & uri = mesh_shape->Uri();
    const gz::common::Mesh *mesh_data = gz::common::MeshManager::Instance()->Load(uri);
    
    if (!mesh_data) {
      return result;
    }
    
    const gz::math::Vector3d scale = mesh_shape->Scale();
    uint16_t vertex_offset = 0;
    
    for (unsigned int i = 0; i < mesh_data->SubMeshCount(); ++i) {
      auto submesh_weak = mesh_data->SubMeshByIndex(i);
      auto submesh = submesh_weak.lock();
      if (!submesh) continue;
      
      for (unsigned int v = 0; v < submesh->VertexCount(); ++v) {
        const auto & vertex = submesh->Vertex(v);
        result.vertices.push_back(static_cast<float>(vertex.X() * scale.X()));
        result.vertices.push_back(static_cast<float>(vertex.Y() * scale.Y()));
        result.vertices.push_back(static_cast<float>(vertex.Z() * scale.Z()));
      }
      
      for (unsigned int x = 0; x < submesh->IndexCount(); ++x) {
        result.indices.push_back(submesh->Index(x) + vertex_offset);
      }
      
      vertex_offset += submesh->VertexCount();
    }
  }
  
  return result;
}

//=============================================================================
bool RTManager::WaitForFrame(uint64_t _frameId, uint32_t _expectedResults,
                              uint32_t _timeoutMs)
{
  if (!this->zenoh_publisher_)
    return false;
  return this->zenoh_publisher_->WaitForFrame(_frameId, _expectedResults, _timeoutMs);
}

//=============================================================================
uint64_t RTManager::GetLastRoundTripUs() const
{
  if (!this->zenoh_publisher_)
    return 0;
  return this->zenoh_publisher_->GetLastRoundTripUs();
}

//=============================================================================
double RTManager::GetAverageRoundTripUs() const
{
  if (!this->zenoh_publisher_)
    return 0.0;
  return this->zenoh_publisher_->GetAverageRoundTripUs();
}

//=============================================================================
void RTManager::MarkSceneDirty()
{
  this->sceneDirty_ = true;
}

//=============================================================================
bool RTManager::IsSceneDirty() const
{
  return this->sceneDirty_;
}

//=============================================================================
bool RTManager::NeedsRebuild(const gz::sim::EntityComponentManager & _ecm) const
{
  std::unordered_set<gz::sim::Entity> current;
  _ecm.Each<gz::sim::components::Visual, gz::sim::components::Geometry>(
    [&](const gz::sim::Entity _e, const auto *, const auto *)->bool {
      current.insert(_e);
      return true;
    });
  
  if (current.size() != this->gz_entity_to_instance_index_.size()) {
    return true;
  }
  
  for (const auto & kv : this->gz_entity_to_instance_index_) {
    if (!current.count(kv.first)) {
      return true;
    }
  }
  
  return false;
}

//=============================================================================
void RTManager::RebuildScene(const gz::sim::EntityComponentManager & _ecm)
{
  gzmsg << "RTManager: Rebuilding ray-tracing scene due to entity changes." << std::endl;
  
  // Notify consumer to rebuild
  if (this->zenoh_publisher_ && this->zenoh_publisher_->IsConnected()) {
    this->zenoh_publisher_->PublishSceneCommand(scene::SceneCommandType::RebuildScene);
  }
  
  // Rebuild the scene
  this->BuildScene(_ecm);
  this->sceneDirty_ = false;
  
  gzmsg << "RTManager: Scene rebuilt successfully." << std::endl;
}

} // namespace wgpu_sensor
