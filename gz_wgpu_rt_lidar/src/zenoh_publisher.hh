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

#include <flatbuffers/flatbuffers.h>
#include </usr/include/zenoh.h>

#ifndef ZENOH_C_MAJOR
#error "ZENOH_C_MAJOR is not defined. Unexpected Zenoh header layout."
#endif

#if (ZENOH_C_MAJOR != 1) || (ZENOH_C_MINOR != 7)
#error "Incompatible Zenoh C headers detected. Expected Zenoh C 1.7.x headers."
#endif

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "scene_generated.h"

#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace wgpu_sensor
{

/// \brief Configuration for Zenoh publisher
struct ZenohConfig
{
  std::string scene_init_key = "rt_lidar/scene/init";
  std::string scene_update_key = "rt_lidar/scene/update";
  std::string scene_command_key = "rt_lidar/scene/command";
  std::string depth_result_key = "rt_lidar/render/depth";
  std::string lidar_result_key = "rt_lidar/render/lidar";
};

/// \brief Zenoh-based scene publisher for decoupled rendering
class ZenohPublisher
{
public:
  ZenohPublisher();
  ~ZenohPublisher();

  bool Initialize(const ZenohConfig& _config = ZenohConfig());
  void Shutdown();
  bool IsConnected() const;

  void PublishSceneInit(
    const std::vector<std::tuple<uint32_t, std::vector<float>, std::vector<uint16_t>>>& _meshes,
    const std::vector<std::tuple<uint64_t, uint32_t, uint32_t, gz::math::Pose3d>>& _instances,
    const std::vector<std::tuple<uint64_t, std::string, std::string, uint32_t, uint32_t, float, float, float>>& _depthCameras,
    const std::vector<std::tuple<uint64_t, std::string, std::string, uint32_t, uint32_t,
                                  float, float, float, float, float, float, float, float>>& _lidars);

  void PublishSceneUpdate(
    uint64_t _frameId,
    uint32_t _expectedResults,
    const std::chrono::nanoseconds& _simTime,
    const std::vector<std::tuple<uint64_t, uint32_t, uint32_t, gz::math::Pose3d>>& _updates,
    const std::vector<std::tuple<uint64_t, uint8_t, gz::math::Pose3d,
                                  std::chrono::nanoseconds, std::string>>& _renderRequests);

  void PublishSceneCommand(scene::SceneCommandType _command);

  /// \brief Block until all results for _frameId arrive or timeout.
  /// \return true if all results arrived, false on timeout
  bool WaitForFrame(uint64_t _frameId, uint32_t _expectedResults,
                    uint32_t _timeoutMs = 200);

  double GetAverageLatencyUs() const;
  uint64_t GetLastRoundTripUs() const { return last_roundtrip_us_.load(); }
  double GetAverageRoundTripUs() const;

private:
  static void OnDepthResult(z_loaned_sample_t* _sample, void* _context);
  static void OnLidarResult(z_loaned_sample_t* _sample, void* _context);
  static void OnSubscriberDrop(void* _context);

  void HandleDepthResult(z_loaned_sample_t* _sample);
  void HandleLidarResult(z_loaned_sample_t* _sample);
  void OnResultReceived(uint64_t _frameId);

  void PublishBytes(const z_loaned_publisher_t* _pub, const uint8_t* _data, size_t _len);

  // --- Publish path ---
  std::unique_ptr<flatbuffers::FlatBufferBuilder> builder_;
  z_owned_session_t session_;
  z_owned_publisher_t pub_scene_init_;
  z_owned_publisher_t pub_scene_update_;
  z_owned_publisher_t pub_scene_command_;
  z_owned_subscriber_t sub_depth_result_;
  z_owned_subscriber_t sub_lidar_result_;
  ZenohConfig config_;
  std::atomic<bool> connected_{false};
  mutable std::mutex pub_mutex_;

  // --- Result receive path (separate lock to avoid contention) ---
  gz::transport::Node node_;
  std::unordered_map<std::string, gz::transport::Node::Publisher> depth_publishers_;
  std::unordered_map<std::string, gz::transport::Node::Publisher> lidar_publishers_;
  mutable std::mutex result_mutex_;

  // --- Frame synchronization ---
  std::atomic<uint64_t> pending_frame_id_{0};
  std::atomic<uint32_t> pending_expected_{0};
  std::atomic<uint32_t> pending_received_{0};
  std::condition_variable frame_cv_;
  std::mutex frame_wait_mutex_;
  std::chrono::steady_clock::time_point dispatch_time_;

  // --- Statistics ---
  std::atomic<uint64_t> publish_count_{0};
  std::atomic<uint64_t> total_latency_us_{0};
  std::atomic<uint64_t> last_roundtrip_us_{0};
  std::atomic<uint64_t> roundtrip_count_{0};
  std::atomic<uint64_t> total_roundtrip_us_{0};
};

}  // namespace wgpu_sensor
