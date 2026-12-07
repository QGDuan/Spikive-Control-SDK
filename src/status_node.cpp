#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include <livox_ros_driver2/CustomMsg.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SysStatus.h>
#include <mavros_msgs/VehicleInfoGet.h>
#include <nav_msgs/Odometry.h>
#include <openssl/evp.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>

#include <spikive_control_sdk/HealthStatus.h>
#include <spikive_control_sdk/VersionStatus.h>
#include <spikive_control_sdk/config.h>

namespace spikive_control_sdk
{
namespace
{
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
constexpr auto kRateWindow = std::chrono::seconds(1);
constexpr auto kVersionRetry = std::chrono::seconds(2);
constexpr std::uint32_t kCriticalSensors = 0x0f;  // Primary gyro, accelerometer, magnetometer, absolute pressure.
constexpr int kMavAutopilotPx4 = 12;
constexpr char kUnknown[] = "unknown";

bool expired(Time last, Time now, double timeout)
{
  return std::chrono::duration<double>(now - last).count() >= timeout;
}

bool fresh(Time last, Time now, double timeout)
{
  return last != Time{} && !expired(last, now, timeout);
}

std::string artifactDigest(std::istream& artifact)
{
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1)
    return {};
  char buffer[64 * 1024];
  while (artifact.read(buffer, sizeof(buffer)) || artifact.gcount() > 0)
  {
    if (EVP_DigestUpdate(ctx.get(), buffer, static_cast<std::size_t>(artifact.gcount())) != 1)
      return {};
  }
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int size = 0;
  if (artifact.bad() || !artifact.eof() || EVP_DigestFinal_ex(ctx.get(), digest, &size) != 1)
    return {};
  std::ostringstream hex;
  hex << std::hex << std::setfill('0');
  for (unsigned int i = 0; i < size; ++i)
    hex << std::setw(2) << static_cast<unsigned int>(digest[i]);
  return hex.str();
}

std::string artifactRevision(const std::string& path)
{
  if (path.empty())
    return kUnknown;
  std::ifstream manifest(path);
  std::string revision, digest, artifact;
  if (manifest >> revision >> digest && std::getline(manifest >> std::ws, artifact) &&
      (revision.size() == 40 || revision.size() == 64) &&
      revision.find_first_not_of("0123456789abcdef") == std::string::npos &&
      revision.find_first_not_of('0') != std::string::npos &&
      digest.size() == 64 && !artifact.empty() && artifact.front() == '/')
  {
    std::ifstream executable(artifact, std::ios::binary);
    if (executable && artifactDigest(executable) == digest)
      return revision;
  }
  ROS_WARN_STREAM("Cannot verify deployment artifact from " << path);
  return kUnknown;
}

std::string flightVersion(const mavros_msgs::VehicleInfoGet& info)
{
  if (!info.response.success)
    return kUnknown;
  for (const auto& vehicle : info.response.vehicles)
  {
    const auto version = vehicle.flight_sw_version;
    if (vehicle.autopilot != kMavAutopilotPx4 || version == 0 || version == UINT32_MAX ||
        !(vehicle.available_info & mavros_msgs::VehicleInfo::HAVE_INFO_AUTOPILOT_VERSION))
      continue;
    return std::to_string((version >> 24) & 0xff) + "." +
           std::to_string((version >> 16) & 0xff) + "." +
           std::to_string((version >> 8) & 0xff);
  }
  return kUnknown;
}

class StreamQuality
{
public:
  void observe(Time now, bool sparse, double timeout)
  {
    if (!fresh(last, now, timeout))
      *this = StreamQuality{};
    last = now;
    if (first_ == Time{})
      first_ = now;
    samples_.push_back(now);
    prune(now);
    if (!sparse)
      sparse_since_ = Time{};
    else if (sparse_since_ == Time{})
      sparse_since_ = now;
  }

  bool degraded(Time now, double minimum_hz, double duration)
  {
    prune(now);
    // Count arrivals over a full one-second window, including any silence since the last frame.
    if (now - first_ < kRateWindow || samples_.size() >= minimum_hz)
      low_rate_since_ = Time{};
    else if (low_rate_since_ == Time{})
      low_rate_since_ = now;
    return (low_rate_since_ != Time{} && expired(low_rate_since_, now, duration)) ||
           (sparse_since_ != Time{} && expired(sparse_since_, now, duration));
  }

  Time last{};

private:
  void prune(Time now)
  {
    while (!samples_.empty() && now - samples_.front() >= kRateWindow)
      samples_.pop_front();
  }

  Time first_{}, low_rate_since_{}, sparse_since_{};
  std::deque<Time> samples_;
};

class StatusNode
{
public:
  StatusNode()
  {
    const auto config = Config::load(private_);
    world_frame_ = config.world_frame;
    private_.param("status/flight_timeout_s", flight_timeout_, 3.0);
    private_.param("status/stream_timeout_s", stream_timeout_, 1.0);
    private_.param("status/low_rate_hz", low_rate_, 7.0);
    private_.param("status/low_quality_duration_s", low_duration_, 2.0);
    private_.param("status/mid360_min_points", min_points_, 10000);
    private_.param("status/slam_expected", slam_expected_, true);
    private_.param<std::string>("status/vehicle_info_service", vehicle_service_, "/mavros/vehicle_info_get");
    for (double value : {flight_timeout_, stream_timeout_, low_rate_, low_duration_})
    {
      if (!std::isfinite(value) || value <= 0)
        throw std::invalid_argument("Status timeouts, rate and duration must be finite and positive");
    }
    if (min_points_ < 0)
      throw std::invalid_argument("status/mid360_min_points must be nonnegative");

    const auto topic = [this](const std::string& key, const std::string& fallback) {
      return private_.param("status/" + key, fallback);
    };
    const auto prefix = "/drone_" + std::to_string(config.drone_id);
    state_sub_ = nh_.subscribe(config.mavros_state_topic, 10, &StatusNode::onState, this);
    sys_sub_ = nh_.subscribe(topic("sys_status_topic", "/mavros/sys_status"), 10, &StatusNode::onSystem, this);
    cloud_sub_ = nh_.subscribe(topic("mid360_topic", "/livox/lidar"), 20, &StatusNode::onCloud, this);
    odom_sub_ = nh_.subscribe(config.navigation_odometry_topic, 20, &StatusNode::onOdometry, this);
    rc_sub_ = nh_.subscribe(topic("rc_topic", "/mavros/rc/in"), 10, &StatusNode::onRc, this);
    slam_sub_ = nh_.subscribe(prefix + "_slam_expected", 4, &StatusNode::onSlamExpected, this);
    health_pub_ = nh_.advertise<HealthStatus>("/nav/status/health", 4);
    version_pub_ = nh_.advertise<VersionStatus>("/nav/status/version", 4, true);

    version_.sdk_version = SPIKIVE_SDK_VERSION;
    version_.flight_controller_version = kUnknown;
    version_.planner_revision = artifactRevision(topic("planner_manifest", ""));
    version_.slam_revision = artifactRevision(topic("slam_manifest", ""));
    publishVersion();

    started_ = slam_wait_since_ = Clock::now();
    timer_ = nh_.createSteadyTimer(ros::WallDuration(0.5), &StatusNode::publishHealth, this);
    worker_ = std::thread(&StatusNode::versionWorker, this);
  }

  ~StatusNode()
  {
    {
      std::lock_guard<std::mutex> lock(query_mutex_);
      stop_worker_ = true;
    }
    query_cv_.notify_one();
    worker_.join();
  }

private:
  void onState(const mavros_msgs::State::ConstPtr& msg)
  {
    const auto now = Clock::now();
    if (msg->connected && (!connected_ || !fresh(last_state_, now, flight_timeout_)))
    {
      connected_since_ = now;
      last_system_ = last_rc_ = Time{};
      resetFlightVersion(true);
    }
    else if (!msg->connected && connected_)
    {
      resetFlightVersion(false);
    }
    connected_ = msg->connected;
    last_state_ = now;
  }

  void onSystem(const mavros_msgs::SysStatus::ConstPtr& msg)
  {
    const auto now = Clock::now();
    if (!flightOnline(now))
      return;
    last_system_ = now;
    const auto checked = msg->sensors_present & msg->sensors_enabled & kCriticalSensors;
    sensor_failure_ = (checked & ~msg->sensors_health) != 0;
  }

  void onCloud(const livox_ros_driver2::CustomMsg::ConstPtr& msg)
  {
    cloud_.observe(Clock::now(), msg->point_num < static_cast<std::uint32_t>(min_points_), stream_timeout_);
  }

  void onOdometry(const nav_msgs::Odometry::ConstPtr& msg)
  {
    const auto now = Clock::now();
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    const bool continuing = fresh(odom_.last, now, stream_timeout_);
    odom_.observe(now, false, stream_timeout_);
    odom_valid_ = msg->header.frame_id == world_frame_ && !msg->header.stamp.isZero() &&
                  std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
                  std::isfinite(norm) && norm > 1e-12;
    if (!continuing || !odom_valid_)
    {
      odom_stamp_ = ros::Time{};
      odom_progress_ = now;
    }
    if (!odom_valid_)
      return;
    if (msg->header.stamp > odom_stamp_)
    {
      if (!odom_stamp_.isZero())
        slam_expected_ = true;
      odom_progress_ = now;
      odom_stamp_ = msg->header.stamp;
    }
  }

  void onSlamExpected(const std_msgs::Bool::ConstPtr& msg)
  {
    slam_expected_ = msg->data;
    slam_wait_since_ = Clock::now();
    if (!slam_expected_)
    {
      odom_ = StreamQuality{};
      odom_stamp_ = ros::Time{};
    }
  }

  void onRc(const mavros_msgs::RCIn::ConstPtr& msg)
  {
    const auto now = Clock::now();
    if (!flightOnline(now))
      return;
    last_rc_ = now;
    rc_valid_ = std::any_of(msg->channels.begin(), msg->channels.end(),
                            [](std::uint16_t pwm) { return pwm >= 800 && pwm <= 2200; });
  }

  bool flightOnline(Time now) const
  {
    return connected_ && fresh(last_state_, now, flight_timeout_);
  }

  std::uint8_t flightHealth(Time now) const
  {
    if (last_state_ == Time{} && !expired(started_, now, flight_timeout_))
      return HealthStatus::UNKNOWN;
    if (!flightOnline(now))
      return HealthStatus::ERROR;
    if (fresh(last_system_, now, flight_timeout_))
      return sensor_failure_ ? HealthStatus::ERROR : HealthStatus::OK;
    if (last_system_ == Time{} && !expired(connected_since_, now, flight_timeout_))
      return HealthStatus::UNKNOWN;
    return HealthStatus::WARN;
  }

  std::uint8_t rcHealth(Time now) const
  {
    if (!flightOnline(now))
      return HealthStatus::UNKNOWN;
    if (fresh(last_rc_, now, stream_timeout_))
      return rc_valid_ ? HealthStatus::OK : HealthStatus::ERROR;
    if (last_rc_ == Time{} && !expired(connected_since_, now, stream_timeout_))
      return HealthStatus::UNKNOWN;
    return HealthStatus::ERROR;
  }

  std::uint8_t cloudHealth(Time now)
  {
    if (cloud_.last == Time{} && !expired(started_, now, stream_timeout_))
      return HealthStatus::UNKNOWN;
    if (!fresh(cloud_.last, now, stream_timeout_))
      return HealthStatus::ERROR;
    return cloud_.degraded(now, low_rate_, low_duration_) ? HealthStatus::WARN : HealthStatus::OK;
  }

  std::uint8_t slamHealth(Time now)
  {
    if (!slam_expected_)
      return HealthStatus::DISABLED;
    if (odom_.last == Time{} && !expired(slam_wait_since_, now, stream_timeout_))
      return HealthStatus::UNKNOWN;
    if (!fresh(odom_.last, now, stream_timeout_) || !odom_valid_ || expired(odom_progress_, now, stream_timeout_))
      return HealthStatus::ERROR;
    return odom_.degraded(now, low_rate_, low_duration_) ? HealthStatus::WARN : HealthStatus::OK;
  }

  void publishHealth(const ros::SteadyTimerEvent&)
  {
    const auto now = Clock::now();
    HealthStatus health;
    health.header.stamp = ros::Time::now();
    health.flight_controller = flightHealth(now);
    health.mid360_cloud = cloudHealth(now);
    health.slam_odometry = slamHealth(now);
    health.rc_input = rcHealth(now);
    health_pub_.publish(health);

    if (connected_ && !flightOnline(now))
    {
      connected_ = false;
      resetFlightVersion(false);
    }
    std::string flight_version;
    {
      std::lock_guard<std::mutex> lock(query_mutex_);
      flight_version = query_version_;
    }
    if (flight_version != version_.flight_controller_version)
    {
      version_.flight_controller_version = flight_version;
      publishVersion();
    }
  }

  void publishVersion()
  {
    version_.header.stamp = ros::Time::now();
    version_pub_.publish(version_);
  }

  void resetFlightVersion(bool online)
  {
    {
      std::lock_guard<std::mutex> lock(query_mutex_);
      ++query_generation_;
      query_online_ = online;
      query_version_ = kUnknown;
    }
    // Keep each connection epoch visible, even if it starts and ends between health ticks.
    if (version_.flight_controller_version != kUnknown)
    {
      version_.flight_controller_version = kUnknown;
      publishVersion();
    }
    query_cv_.notify_one();
  }

  void versionWorker()
  {
    std::unique_lock<std::mutex> lock(query_mutex_);
    while (!stop_worker_)
    {
      query_cv_.wait(lock, [this] { return stop_worker_ || (query_online_ && query_version_ == kUnknown); });
      if (stop_worker_)
        break;
      const auto generation = query_generation_;
      lock.unlock();

      // A call on a stalled service may block this worker. ROS shutdown closes its transport.
      auto client = nh_.serviceClient<mavros_msgs::VehicleInfoGet>(vehicle_service_);
      mavros_msgs::VehicleInfoGet info;
      const auto version = client.call(info) ? flightVersion(info) : kUnknown;

      lock.lock();
      if (generation != query_generation_ || stop_worker_)
        continue;
      query_version_ = version;
      if (version == kUnknown)
        query_cv_.wait_for(lock, kVersionRetry, [this, generation] {
          return stop_worker_ || query_generation_ != generation;
        });
    }
  }

  ros::NodeHandle nh_, private_{"~"};
  ros::Publisher health_pub_, version_pub_;
  ros::Subscriber state_sub_, sys_sub_, cloud_sub_, odom_sub_, rc_sub_, slam_sub_;
  ros::SteadyTimer timer_;
  std::string world_frame_, vehicle_service_;
  double flight_timeout_, stream_timeout_, low_rate_, low_duration_;
  int min_points_;
  bool slam_expected_, connected_{false}, sensor_failure_{false}, odom_valid_{false}, rc_valid_{false};
  Time started_{}, last_state_{}, connected_since_{}, last_system_{}, last_rc_{}, slam_wait_since_{}, odom_progress_{};
  StreamQuality cloud_, odom_;
  ros::Time odom_stamp_;
  VersionStatus version_;
  std::mutex query_mutex_;
  std::condition_variable query_cv_;
  std::thread worker_;
  std::string query_version_{kUnknown};
  std::uint64_t query_generation_{0};
  bool query_online_{false}, stop_worker_{false};
};
}  // namespace
}  // namespace spikive_control_sdk

int main(int argc, char** argv)
{
  ros::init(argc, argv, "spikive_status_node");
  try
  {
    spikive_control_sdk::StatusNode node;
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
  return 0;
}
