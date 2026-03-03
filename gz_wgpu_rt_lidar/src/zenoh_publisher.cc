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

#include "zenoh_publisher.hh"

#include <gz/common/Console.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>

#include <cstring>

namespace wgpu_sensor
{

//////////////////////////////////////////////////
ZenohPublisher::ZenohPublisher()
{
  std::memset(&this->session_, 0, sizeof(this->session_));
  std::memset(&this->pub_scene_init_, 0, sizeof(this->pub_scene_init_));
  std::memset(&this->pub_scene_update_, 0, sizeof(this->pub_scene_update_));
  std::memset(&this->pub_scene_command_, 0, sizeof(this->pub_scene_command_));
  std::memset(&this->sub_depth_result_, 0, sizeof(this->sub_depth_result_));
  std::memset(&this->sub_lidar_result_, 0, sizeof(this->sub_lidar_result_));
  this->builder_ = std::make_unique<flatbuffers::FlatBufferBuilder>(4096);
}

//////////////////////////////////////////////////
ZenohPublisher::~ZenohPublisher()
{
  this->Shutdown();
}

//////////////////////////////////////////////////
bool ZenohPublisher::Initialize(const ZenohConfig& _config)
{
  std::lock_guard<std::mutex> lock(this->pub_mutex_);

  if (this->connected_)
  {
    gzwarn << "ZenohPublisher already initialized" << std::endl;
    return true;
  }

  this->config_ = _config;

  z_owned_config_t config;
  if (z_config_default(&config) != Z_OK)
  {
    gzerr << "Failed to create Zenoh config" << std::endl;
    return false;
  }

  z_open_options_t open_opts;
  z_open_options_default(&open_opts);

  if (z_open(&this->session_, z_move(config), &open_opts) != Z_OK)
  {
    gzerr << "Failed to open Zenoh session" << std::endl;
    return false;
  }
  gzmsg << "Zenoh session opened" << std::endl;

  z_publisher_options_t pub_opts;
  z_publisher_options_default(&pub_opts);

  // Scene init publisher
  z_owned_keyexpr_t key_init;
  if (z_keyexpr_from_str(&key_init, this->config_.scene_init_key.c_str()) != Z_OK)
  {
    gzerr << "Failed to create scene init key expression" << std::endl;
    z_drop(z_move(this->session_));
    return false;
  }
  if (z_declare_publisher(z_loan(this->session_), &this->pub_scene_init_,
                          z_loan(key_init), &pub_opts) != Z_OK)
  {
    gzerr << "Failed to declare scene init publisher" << std::endl;
    z_drop(z_move(key_init));
    z_drop(z_move(this->session_));
    return false;
  }
  z_drop(z_move(key_init));

  // Scene update publisher
  z_owned_keyexpr_t key_update;
  if (z_keyexpr_from_str(&key_update, this->config_.scene_update_key.c_str()) != Z_OK)
  {
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  if (z_declare_publisher(z_loan(this->session_), &this->pub_scene_update_,
                          z_loan(key_update), &pub_opts) != Z_OK)
  {
    z_drop(z_move(key_update));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  z_drop(z_move(key_update));

  // Scene command publisher
  z_owned_keyexpr_t key_command;
  if (z_keyexpr_from_str(&key_command, this->config_.scene_command_key.c_str()) != Z_OK)
  {
    z_drop(z_move(this->pub_scene_update_));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  if (z_declare_publisher(z_loan(this->session_), &this->pub_scene_command_,
                          z_loan(key_command), &pub_opts) != Z_OK)
  {
    z_drop(z_move(key_command));
    z_drop(z_move(this->pub_scene_update_));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  z_drop(z_move(key_command));

  // Depth result subscriber
  z_owned_keyexpr_t key_depth_result;
  if (z_keyexpr_from_str(&key_depth_result, this->config_.depth_result_key.c_str()) != Z_OK)
  {
    z_drop(z_move(this->pub_scene_command_));
    z_drop(z_move(this->pub_scene_update_));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  z_owned_closure_sample_t depth_callback;
  z_closure_sample(&depth_callback, ZenohPublisher::OnDepthResult,
                   ZenohPublisher::OnSubscriberDrop, this);
  z_subscriber_options_t sub_opts;
  z_subscriber_options_default(&sub_opts);
  if (z_declare_subscriber(z_loan(this->session_), &this->sub_depth_result_,
                           z_loan(key_depth_result), z_move(depth_callback), &sub_opts) != Z_OK)
  {
    z_drop(z_move(key_depth_result));
    z_drop(z_move(this->pub_scene_command_));
    z_drop(z_move(this->pub_scene_update_));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  z_drop(z_move(key_depth_result));

  // Lidar result subscriber
  z_owned_keyexpr_t key_lidar_result;
  if (z_keyexpr_from_str(&key_lidar_result, this->config_.lidar_result_key.c_str()) != Z_OK)
  {
    z_drop(z_move(this->sub_depth_result_));
    z_drop(z_move(this->pub_scene_command_));
    z_drop(z_move(this->pub_scene_update_));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  z_owned_closure_sample_t lidar_callback;
  z_closure_sample(&lidar_callback, ZenohPublisher::OnLidarResult,
                   ZenohPublisher::OnSubscriberDrop, this);
  if (z_declare_subscriber(z_loan(this->session_), &this->sub_lidar_result_,
                           z_loan(key_lidar_result), z_move(lidar_callback), &sub_opts) != Z_OK)
  {
    z_drop(z_move(key_lidar_result));
    z_drop(z_move(this->sub_depth_result_));
    z_drop(z_move(this->pub_scene_command_));
    z_drop(z_move(this->pub_scene_update_));
    z_drop(z_move(this->pub_scene_init_));
    z_drop(z_move(this->session_));
    return false;
  }
  z_drop(z_move(key_lidar_result));

  this->connected_ = true;
  gzmsg << "ZenohPublisher initialized: "
        << this->config_.scene_init_key << ", "
        << this->config_.depth_result_key << ", "
        << this->config_.lidar_result_key << std::endl;
  return true;
}

//////////////////////////////////////////////////
void ZenohPublisher::Shutdown()
{
  std::lock_guard<std::mutex> lock(this->pub_mutex_);

  if (!this->connected_)
    return;

  z_drop(z_move(this->sub_lidar_result_));
  z_drop(z_move(this->sub_depth_result_));
  z_drop(z_move(this->pub_scene_command_));
  z_drop(z_move(this->pub_scene_update_));
  z_drop(z_move(this->pub_scene_init_));
  z_drop(z_move(this->session_));

  this->connected_ = false;
  gzmsg << "ZenohPublisher shutdown complete" << std::endl;
}

//////////////////////////////////////////////////
bool ZenohPublisher::IsConnected() const
{
  return this->connected_;
}

//////////////////////////////////////////////////
void ZenohPublisher::OnDepthResult(z_loaned_sample_t* _sample, void* _context)
{
  auto* self = static_cast<ZenohPublisher*>(_context);
  if (self) self->HandleDepthResult(_sample);
}

//////////////////////////////////////////////////
void ZenohPublisher::OnLidarResult(z_loaned_sample_t* _sample, void* _context)
{
  auto* self = static_cast<ZenohPublisher*>(_context);
  if (self) self->HandleLidarResult(_sample);
}

//////////////////////////////////////////////////
void ZenohPublisher::OnSubscriberDrop(void* /*_context*/) {}

//////////////////////////////////////////////////
void ZenohPublisher::OnResultReceived(uint64_t _frameId)
{
  if (_frameId == this->pending_frame_id_.load(std::memory_order_relaxed))
  {
    uint32_t received = this->pending_received_.fetch_add(1, std::memory_order_acq_rel) + 1;
    if (received >= this->pending_expected_.load(std::memory_order_relaxed))
    {
      // All results for this frame arrived — record round-trip time
      auto now = std::chrono::steady_clock::now();
      auto rt_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(now - this->dispatch_time_).count());
      this->last_roundtrip_us_.store(rt_us, std::memory_order_relaxed);
      this->total_roundtrip_us_.fetch_add(rt_us, std::memory_order_relaxed);
      this->roundtrip_count_.fetch_add(1, std::memory_order_relaxed);

      // Wake up WaitForFrame
      this->frame_cv_.notify_all();
    }
  }
}

//////////////////////////////////////////////////
void ZenohPublisher::HandleDepthResult(z_loaned_sample_t* _sample)
{
  const z_loaned_bytes_t* payload = z_sample_payload(_sample);

  // Zero-copy contiguous view (avoids memcpy of entire payload)
  z_view_slice_t view;
  const uint8_t* data = nullptr;
  z_owned_slice_t slice_fallback;
  bool used_view = false;

  if (z_bytes_get_contiguous_view(payload, &view) == Z_OK)
  {
    const z_loaned_slice_t* ls = z_view_slice_loan(&view);
    data = z_slice_data(ls);
    used_view = true;
  }
  else
  {
    // Fallback: copy if fragmented
    if (z_bytes_to_slice(payload, &slice_fallback) != Z_OK)
      return;
    const z_loaned_slice_t* ls = z_slice_loan(&slice_fallback);
    data = z_slice_data(ls);
  }

  const scene::DepthFrame* frame = flatbuffers::GetRoot<scene::DepthFrame>(data);
  if (!frame || !frame->topic_name() || !frame->data_mm())
  {
    if (!used_view) z_drop(z_move(slice_fallback));
    return;
  }

  const uint64_t frameId = frame->frame_id();

  // Signal frame completion FIRST — removes gz transport from round-trip critical path
  this->OnResultReceived(frameId);

  // Then republish to Gazebo transport (off critical path)
  {
    std::lock_guard<std::mutex> lock(this->result_mutex_);

    const std::string topic = frame->topic_name()->str();
    auto pubIt = this->depth_publishers_.find(topic);
    if (pubIt == this->depth_publishers_.end())
      pubIt = this->depth_publishers_.emplace(
        topic, this->node_.Advertise<gz::msgs::Image>(topic)).first;

    gz::msgs::Image msg;
    msg.set_width(frame->width());
    msg.set_height(frame->height());
    msg.set_pixel_format_type(gz::msgs::PixelFormatType::L_INT16);
    msg.set_step(frame->width() * sizeof(uint16_t));

    const auto* depthVec = frame->data_mm();
    msg.set_data(reinterpret_cast<const char*>(depthVec->Data()),
                 depthVec->size() * sizeof(uint16_t));

    auto* stamp = msg.mutable_header()->mutable_stamp();
    stamp->set_sec(frame->sim_time_sec());
    stamp->set_nsec(frame->sim_time_nsec());

    auto* frameField = msg.mutable_header()->add_data();
    frameField->set_key("frame_id");
    frameField->add_value(frame->parent_frame_id() ? frame->parent_frame_id()->str() : "");

    pubIt->second.Publish(msg);
  }

  if (!used_view) z_drop(z_move(slice_fallback));
}

//////////////////////////////////////////////////
void ZenohPublisher::HandleLidarResult(z_loaned_sample_t* _sample)
{
  const z_loaned_bytes_t* payload = z_sample_payload(_sample);

  z_view_slice_t view;
  const uint8_t* data = nullptr;
  z_owned_slice_t slice_fallback;
  bool used_view = false;

  if (z_bytes_get_contiguous_view(payload, &view) == Z_OK)
  {
    const z_loaned_slice_t* ls = z_view_slice_loan(&view);
    data = z_slice_data(ls);
    used_view = true;
  }
  else
  {
    if (z_bytes_to_slice(payload, &slice_fallback) != Z_OK)
      return;
    const z_loaned_slice_t* ls = z_slice_loan(&slice_fallback);
    data = z_slice_data(ls);
  }

  const scene::LidarFrame* frame = flatbuffers::GetRoot<scene::LidarFrame>(data);
  if (!frame || !frame->topic_name() || !frame->points_xyzi())
  {
    if (!used_view) z_drop(z_move(slice_fallback));
    return;
  }

  const uint64_t frameId = frame->frame_id();

  // Signal frame completion FIRST
  this->OnResultReceived(frameId);

  // Then republish to Gazebo transport (off critical path)
  {
    std::lock_guard<std::mutex> lock(this->result_mutex_);

    const std::string topic = frame->topic_name()->str();
    auto pubIt = this->lidar_publishers_.find(topic);
    if (pubIt == this->lidar_publishers_.end())
      pubIt = this->lidar_publishers_.emplace(
        topic, this->node_.Advertise<gz::msgs::PointCloudPacked>(topic)).first;

    gz::msgs::PointCloudPacked msg;
    auto* stamp = msg.mutable_header()->mutable_stamp();
    stamp->set_sec(frame->sim_time_sec());
    stamp->set_nsec(frame->sim_time_nsec());

    auto* frameField = msg.mutable_header()->add_data();
    frameField->set_key("frame_id");
    frameField->add_value(frame->parent_frame_id() ? frame->parent_frame_id()->str() : "");

    const auto* points = frame->points_xyzi();
    const uint32_t pointCount = static_cast<uint32_t>(points->size() / 4);

    msg.set_height(1);
    msg.set_width(pointCount);

    auto *f = msg.add_field();
    f->set_name("x"); f->set_offset(0);
    f->set_datatype(gz::msgs::PointCloudPacked::Field::FLOAT32); f->set_count(1);

    f = msg.add_field();
    f->set_name("y"); f->set_offset(4);
    f->set_datatype(gz::msgs::PointCloudPacked::Field::FLOAT32); f->set_count(1);

    f = msg.add_field();
    f->set_name("z"); f->set_offset(8);
    f->set_datatype(gz::msgs::PointCloudPacked::Field::FLOAT32); f->set_count(1);

    f = msg.add_field();
    f->set_name("intensity"); f->set_offset(12);
    f->set_datatype(gz::msgs::PointCloudPacked::Field::FLOAT32); f->set_count(1);

    msg.set_point_step(sizeof(float) * 4);
    msg.set_row_step(pointCount * msg.point_step());
    msg.set_data(reinterpret_cast<const char*>(points->Data()),
                 points->size() * sizeof(float));

    pubIt->second.Publish(msg);
  }

  if (!used_view) z_drop(z_move(slice_fallback));
}

//////////////////////////////////////////////////
bool ZenohPublisher::WaitForFrame(uint64_t _frameId, uint32_t _expectedResults,
                                   uint32_t _timeoutMs)
{
  // Check if results already arrived (fast consumer path — no wait needed)
  if (this->pending_received_.load(std::memory_order_acquire) >= _expectedResults)
    return true;

  // Wait for remaining results or timeout
  std::unique_lock<std::mutex> lk(this->frame_wait_mutex_);
  bool completed = this->frame_cv_.wait_for(lk, std::chrono::milliseconds(_timeoutMs), [this, _expectedResults]() {
    return this->pending_received_.load(std::memory_order_acquire) >= _expectedResults;
  });

  return completed;
}

//////////////////////////////////////////////////
void ZenohPublisher::PublishBytes(const z_loaned_publisher_t* _pub,
                                   const uint8_t* _data, size_t _len)
{
  z_owned_bytes_t payload;
  z_bytes_copy_from_buf(&payload, _data, _len);

  z_publisher_put_options_t opts;
  z_publisher_put_options_default(&opts);

  z_publisher_put(_pub, z_move(payload), &opts);
}

//////////////////////////////////////////////////
void ZenohPublisher::PublishSceneInit(
    const std::vector<std::tuple<uint32_t, std::vector<float>, std::vector<uint16_t>>>& _meshes,
    const std::vector<std::tuple<uint64_t, uint32_t, uint32_t, gz::math::Pose3d>>& _instances,
    const std::vector<std::tuple<uint64_t, std::string, std::string, uint32_t, uint32_t, float, float, float>>& _depthCameras,
    const std::vector<std::tuple<uint64_t, std::string, std::string, uint32_t, uint32_t,
                                  float, float, float, float, float, float, float, float>>& _lidars)
{
  std::lock_guard<std::mutex> lock(this->pub_mutex_);

  if (!this->connected_)
    return;

  this->builder_->Clear();

  std::vector<flatbuffers::Offset<scene::MeshAsset>> mesh_offsets;
  mesh_offsets.reserve(_meshes.size());
  for (const auto& mesh : _meshes)
  {
    const auto& [mesh_id, vertices, indices] = mesh;
    std::vector<scene::Vertex> vertex_structs;
    vertex_structs.reserve(vertices.size() / 3);
    for (size_t i = 0; i + 2 < vertices.size(); i += 3)
      vertex_structs.emplace_back(vertices[i], vertices[i+1], vertices[i+2]);

    auto vertices_vec = this->builder_->CreateVectorOfStructs(vertex_structs);
    auto indices_vec = this->builder_->CreateVector(indices);
    mesh_offsets.push_back(scene::CreateMeshAsset(*this->builder_, mesh_id, vertices_vec, indices_vec));
  }
  auto meshes_vec = this->builder_->CreateVector(mesh_offsets);

  std::vector<flatbuffers::Offset<scene::EntityUpdate>> instance_offsets;
  instance_offsets.reserve(_instances.size());
  for (const auto& inst : _instances)
  {
    const auto& [entity_id, instance_idx, mesh_idx, pose] = inst;
    scene::Vec3 pos(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z());
    scene::Quat rot(pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z(), pose.Rot().W());
    instance_offsets.push_back(scene::CreateEntityUpdate(
      *this->builder_, entity_id, instance_idx, mesh_idx, &pos, &rot));
  }
  auto instances_vec = this->builder_->CreateVector(instance_offsets);

  std::vector<flatbuffers::Offset<scene::DepthCameraConfig>> camera_offsets;
  camera_offsets.reserve(_depthCameras.size());
  for (const auto& cam : _depthCameras)
  {
    const auto& [entity_id, topic_name, parent_frame_id, width, height, horizontal_fov, near_clip, far_clip] = cam;
    auto topic_str = this->builder_->CreateString(topic_name);
    auto frame_str = this->builder_->CreateString(parent_frame_id);
    camera_offsets.push_back(scene::CreateDepthCameraConfig(
      *this->builder_, entity_id, topic_str, frame_str, width, height, horizontal_fov, near_clip, far_clip));
  }
  auto cameras_vec = this->builder_->CreateVector(camera_offsets);

  std::vector<flatbuffers::Offset<scene::LidarConfig>> lidar_offsets;
  lidar_offsets.reserve(_lidars.size());
  for (const auto& lidar : _lidars)
  {
    const auto& [entity_id, topic_name, parent_frame_id, num_lasers, num_steps,
                 min_vert, max_vert, step_vert, min_horiz, max_horiz, step_horiz, min_range, max_range] = lidar;
    auto topic_str = this->builder_->CreateString(topic_name);
    auto frame_str = this->builder_->CreateString(parent_frame_id);
    lidar_offsets.push_back(scene::CreateLidarConfig(
      *this->builder_, entity_id, topic_str, frame_str, num_lasers, num_steps,
      min_vert, max_vert, step_vert, min_horiz, max_horiz, step_horiz, min_range, max_range));
  }
  auto lidars_vec = this->builder_->CreateVector(lidar_offsets);

  auto scene_init = scene::CreateSceneInit(*this->builder_, meshes_vec, instances_vec, cameras_vec, lidars_vec);
  this->builder_->Finish(scene_init);

  this->PublishBytes(z_loan(this->pub_scene_init_),
                     this->builder_->GetBufferPointer(), this->builder_->GetSize());

  gzmsg << "Published scene init: " << _meshes.size() << " meshes, "
        << _instances.size() << " instances, "
        << _depthCameras.size() << " cameras, "
        << _lidars.size() << " lidars" << std::endl;
}

//////////////////////////////////////////////////
void ZenohPublisher::PublishSceneUpdate(
    uint64_t _frameId,
    uint32_t _expectedResults,
    const std::chrono::nanoseconds& _simTime,
    const std::vector<std::tuple<uint64_t, uint32_t, uint32_t, gz::math::Pose3d>>& _updates,
    const std::vector<std::tuple<uint64_t, uint8_t, gz::math::Pose3d,
                                  std::chrono::nanoseconds, std::string>>& _renderRequests)
{
  std::lock_guard<std::mutex> lock(this->pub_mutex_);

  if (!this->connected_)
    return;

  // Arm frame tracking BEFORE publishing so results can never arrive
  // before the tracking is set up (eliminates race with OnResultReceived).
  this->pending_frame_id_.store(_frameId, std::memory_order_release);
  this->pending_expected_.store(_expectedResults, std::memory_order_release);
  this->pending_received_.store(0, std::memory_order_release);
  this->dispatch_time_ = std::chrono::steady_clock::now();

  this->builder_->Clear();

  int64_t sim_time_sec = std::chrono::duration_cast<std::chrono::seconds>(_simTime).count();
  uint32_t sim_time_nsec = static_cast<uint32_t>(
    (_simTime - std::chrono::seconds(sim_time_sec)).count());

  std::vector<flatbuffers::Offset<scene::EntityUpdate>> update_offsets;
  update_offsets.reserve(_updates.size());
  for (const auto& update : _updates)
  {
    const auto& [entity_id, instance_idx, mesh_idx, pose] = update;
    scene::Vec3 pos(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z());
    scene::Quat rot(pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z(), pose.Rot().W());
    update_offsets.push_back(scene::CreateEntityUpdate(
      *this->builder_, entity_id, instance_idx, mesh_idx, &pos, &rot));
  }
  auto updates_vec = this->builder_->CreateVector(update_offsets);

  std::vector<flatbuffers::Offset<scene::RenderRequest>> request_offsets;
  request_offsets.reserve(_renderRequests.size());
  for (const auto& req : _renderRequests)
  {
    const auto& [entity_id, sensor_type, pose, timestamp, topic] = req;
    scene::Vec3 pos(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z());
    scene::Quat rot(pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z(), pose.Rot().W());
    int64_t req_time_sec = std::chrono::duration_cast<std::chrono::seconds>(timestamp).count();
    uint32_t req_time_nsec = static_cast<uint32_t>(
      (timestamp - std::chrono::seconds(req_time_sec)).count());
    request_offsets.push_back(scene::CreateRenderRequestDirect(
      *this->builder_, entity_id, static_cast<scene::SensorType>(sensor_type),
      &pos, &rot, req_time_sec, req_time_nsec, topic.c_str()));
  }
  auto requests_vec = this->builder_->CreateVector(request_offsets);

  auto scene_update = scene::CreateSceneUpdate(
    *this->builder_, _frameId, sim_time_sec, sim_time_nsec, updates_vec, requests_vec);
  this->builder_->Finish(scene_update);

  this->PublishBytes(z_loan(this->pub_scene_update_),
                     this->builder_->GetBufferPointer(), this->builder_->GetSize());

  this->publish_count_++;
}

//////////////////////////////////////////////////
void ZenohPublisher::PublishSceneCommand(scene::SceneCommandType _command)
{
  std::lock_guard<std::mutex> lock(this->pub_mutex_);

  if (!this->connected_)
    return;

  this->builder_->Clear();
  auto scene_command = scene::CreateSceneCommand(*this->builder_, _command);
  this->builder_->Finish(scene_command);

  this->PublishBytes(z_loan(this->pub_scene_command_),
                     this->builder_->GetBufferPointer(), this->builder_->GetSize());

  gzmsg << "Published scene command: " << static_cast<int>(_command) << std::endl;
}

//////////////////////////////////////////////////
double ZenohPublisher::GetAverageLatencyUs() const
{
  if (this->publish_count_ == 0) return 0.0;
  return static_cast<double>(this->total_latency_us_) / this->publish_count_;
}

//////////////////////////////////////////////////
double ZenohPublisher::GetAverageRoundTripUs() const
{
  auto count = this->roundtrip_count_.load();
  if (count == 0) return 0.0;
  return static_cast<double>(this->total_roundtrip_us_.load()) / count;
}

}  // namespace wgpu_sensor
