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

#pragma once

#include "zenoh_publisher.hh"

#include <condition_variable>
#include <memory>
#include <mutex>
#include <queue>
#include <shared_mutex>
#include <thread>
#include <unordered_map>

#include "rtsensor.hh"

#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace wgpu_sensor
{
  class RTManager
  {
public:
  /// \brief Constructor
    RTManager();

  /// \brief Destructor
    ~RTManager();

  /// \brief Initializes the Zenoh publisher
    void Initialize();

  /// \brief Render job struct
    struct RenderJob
    {
    /// \brief Sensor Entity ID
      gz::sim::Entity entityId;
    /// \brief RT Sensor parameters
      std::shared_ptr < rtsensor::RtSensor > sensor;
    /// \brief Sensor World Pose
      gz::math::Pose3d sensorWorldPose;
    /// \brief The Update Info
      gz::sim::UpdateInfo updateInfo;
    /// \brief Parent frame ID
      std::string parentFrameId;
    };

  /// \brief Adds a render job to the queue (publishes to Zenoh)
    void QueueRenderJob(const RenderJob & _job);

  /// \brief Builds the initial ray-tracing scene from world geometry
    void BuildScene(const gz::sim::EntityComponentManager & _ecm);

  /// \brief Updates transforms and publishes a scene update with render
  ///        requests. Returns {frame_id, expected_result_count}.
    std::pair<uint64_t, uint32_t> UpdateTransforms(
      const gz::sim::EntityComponentManager & _ecm);

  /// \brief Block until all render results for _frameId arrive.
  /// \return true if all results arrived, false on timeout
    bool WaitForFrame(uint64_t _frameId, uint32_t _expectedResults,
                      uint32_t _timeoutMs = 200);

  /// \brief Get the last round-trip time in microseconds
    uint64_t GetLastRoundTripUs() const;

  /// \brief Get the average round-trip time in microseconds
    double GetAverageRoundTripUs() const;

  /// \brief Creates the specific sensor renderer (camera or lidar)
    void CreateSensorRenderer(
      const gz::sim::Entity & _entity,
      const std::shared_ptr < rtsensor::RtSensor > &_sensor);

  /// \brief Removes a sensor renderer when the entity is removed
    void RemoveSensorRenderer(const gz::sim::Entity & _entity);

  /// \brief Checks if the scene has been built
    bool IsSceneInitialized() const;

  /// \brief Mark the scene as dirty, requiring a rebuild
    void MarkSceneDirty();

  /// \brief Check if the scene is dirty
    bool IsSceneDirty() const;

  /// \brief Determines if the scene needs to be rebuilt due to entity changes
    bool NeedsRebuild(const gz::sim::EntityComponentManager & _ecm) const;

  /// \brief Rebuild the scene (clears and rebuilds from scratch)
    void RebuildScene(const gz::sim::EntityComponentManager & _ecm);

private:
  /// \brief Collects mesh data from SDF geometry
  struct MeshData {
    std::vector<float> vertices;  // x,y,z triplets
    std::vector<uint16_t> indices;
  };
  
  /// \brief Converts SDF geometry to mesh data
  MeshData convertSDFGeometryToMesh(const sdf::Geometry & geom);

  /// \brief Zenoh publisher for scene updates
  std::unique_ptr<ZenohPublisher> zenoh_publisher_;

  /// \brief Maps a Gazebo entity to a mesh asset index
  std::unordered_map<gz::sim::Entity, uint32_t> gz_entity_to_mesh_index_;

  /// \brief Maps a Gazebo entity to a scene instance index
  std::unordered_map<gz::sim::Entity, uint32_t> gz_entity_to_instance_index_;

  /// \brief Stored mesh data for scene init
  std::vector<std::tuple<uint32_t, std::vector<float>, std::vector<uint16_t>>> mesh_assets_;

  /// \brief Stored instance data for scene init
  std::vector<std::tuple<uint64_t, uint32_t, uint32_t, gz::math::Pose3d>> instances_;

  /// \brief Stored depth camera configs
  /// tuple: entity_id, topic_name, parent_frame_id, width, height, horizontal_fov, near_clip, far_clip
  std::vector<std::tuple<uint64_t, std::string, std::string, uint32_t, uint32_t, float, float, float>> depth_cameras_;

  /// \brief Stored lidar configs
  /// tuple: entity_id, topic_name, parent_frame_id, num_lasers, num_steps, 
  ///        min_vert, max_vert, step_vert, min_horiz, max_horiz, step_horiz, min_range, max_range
  std::vector<std::tuple<uint64_t, std::string, std::string, uint32_t, uint32_t,
                          float, float, float, float, float, float, float, float>> lidars_;

  /// \brief Pending render requests for current frame
  std::vector<std::tuple<uint64_t, uint8_t, gz::math::Pose3d, 
                          std::chrono::nanoseconds, std::string>> pending_render_requests_;

  /// \brief Current frame ID
  uint64_t frame_id_{0};

  /// \brief Mutex for thread-safe access
  mutable std::mutex mutex_;

  /// \brief Flag indicating if the scene has been initialized
  bool scene_initialized_{false};

  /// \brief Flag indicating if the scene needs to be rebuilt due to entity changes
  bool sceneDirty_{false};
  };
}
