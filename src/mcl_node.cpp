/**
 * @file mcl_node.cpp
 * @brief MCLノードの実装（ROS 2インターフェース）
 */

#include "Monte_Carlo_Localization/mcl_node.hpp"

#include <cmath>
#include <chrono>

namespace mcl
{

MCLNode::MCLNode(const rclcpp::NodeOptions & options)
: Node("mcl_node", options),
  particle_count_(500),
  initial_pose_x_(0.0),
  initial_pose_y_(0.0),
  initial_pose_a_(0.0),
  update_min_d_(0.2),
  update_min_a_(0.5),
  alpha_1_(0.2),
  alpha_2_(0.2),
  alpha_3_(0.2),
  alpha_4_(0.2),
  laser_sigma_hit_(0.2),
  imu_fusion_(true),
  map_frame_("map"),
  odom_frame_("odom"),
  base_frame_("base_link"),
  map_received_(false),
  odom_received_(false),
  initialized_(false),
  imu_received_(false),
  last_update_x_(0.0),
  last_update_y_(0.0),
  last_update_theta_(0.0)
{
  // パラメータの宣言と読み込み
  declareParameters();

  // パーティクルフィルタの初期化
  pf_ = std::make_unique<ParticleFilter>();
  pf_->setMotionNoiseParams(alpha_1_, alpha_2_, alpha_3_, alpha_4_);
  pf_->setLaserSigmaHit(laser_sigma_hit_);
  pf_->initialize(initial_pose_x_, initial_pose_y_, initial_pose_a_, particle_count_);

  // TFの初期化
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  // Subscriberの作成
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", rclcpp::QoS(1).transient_local(),
    std::bind(&MCLNode::mapCallback, this, std::placeholders::_1));

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    std::bind(&MCLNode::scanCallback, this, std::placeholders::_1));

  initialpose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", 10,
    std::bind(&MCLNode::initialposeCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    std::bind(&MCLNode::odomCallback, this, std::placeholders::_1));

  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "/imu", rclcpp::SensorDataQoS(),
    std::bind(&MCLNode::imuCallback, this, std::placeholders::_1));

  // Publisherの作成
  mcl_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/mcl_pose", 10);

  particle_cloud_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
    "/particle_cloud", 10);

  mcl_likelihood_pub_ = this->create_publisher<std_msgs::msg::Float32>(
    "/mcl_likelihood", 10);

  RCLCPP_INFO(this->get_logger(), "MCL Node initialized with %d particles", particle_count_);
}

// ==================== パラメータ ====================

void MCLNode::declareParameters()
{
  // パーティクル数
  this->declare_parameter<int>("particle_count", 500);
  particle_count_ = this->get_parameter("particle_count").as_int();

  // 初期位置
  this->declare_parameter<double>("initial_pose_x", 0.0);
  this->declare_parameter<double>("initial_pose_y", 0.0);
  this->declare_parameter<double>("initial_pose_a", 0.0);
  initial_pose_x_ = this->get_parameter("initial_pose_x").as_double();
  initial_pose_y_ = this->get_parameter("initial_pose_y").as_double();
  initial_pose_a_ = this->get_parameter("initial_pose_a").as_double();

  // 更新閾値
  this->declare_parameter<double>("update_min_d", 0.2);
  this->declare_parameter<double>("update_min_a", 0.5);
  update_min_d_ = this->get_parameter("update_min_d").as_double();
  update_min_a_ = this->get_parameter("update_min_a").as_double();

  // 動作モデルのノイズパラメータ
  this->declare_parameter<double>("alpha_1", 0.2);
  this->declare_parameter<double>("alpha_2", 0.2);
  this->declare_parameter<double>("alpha_3", 0.2);
  this->declare_parameter<double>("alpha_4", 0.2);
  alpha_1_ = this->get_parameter("alpha_1").as_double();
  alpha_2_ = this->get_parameter("alpha_2").as_double();
  alpha_3_ = this->get_parameter("alpha_3").as_double();
  alpha_4_ = this->get_parameter("alpha_4").as_double();

  // センサモデルのパラメータ
  this->declare_parameter<double>("laser_sigma_hit", 0.2);
  laser_sigma_hit_ = this->get_parameter("laser_sigma_hit").as_double();

  // IMU融合
  this->declare_parameter<bool>("imu_fusion", true);
  imu_fusion_ = this->get_parameter("imu_fusion").as_bool();

  // フレームID
  this->declare_parameter<std::string>("map_frame", "map");
  this->declare_parameter<std::string>("odom_frame", "odom");
  this->declare_parameter<std::string>("base_frame", "base_link");
  map_frame_ = this->get_parameter("map_frame").as_string();
  odom_frame_ = this->get_parameter("odom_frame").as_string();
  base_frame_ = this->get_parameter("base_frame").as_string();
}

// ==================== コールバック関数 ====================

void MCLNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "Map received: %d x %d, resolution: %.3f",
    msg->info.width, msg->info.height, msg->info.resolution);

  // MapInfo構造体に変換
  MapInfo map_info;
  map_info.width = msg->info.width;
  map_info.height = msg->info.height;
  map_info.resolution = msg->info.resolution;
  map_info.origin_x = msg->info.origin.position.x;
  map_info.origin_y = msg->info.origin.position.y;
  map_info.data = msg->data;

  pf_->setMap(map_info);
  map_received_ = true;
}

void MCLNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  // 地図とオドメトリを受信していない場合はスキップ
  if (!map_received_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "Map not received yet, skipping scan callback");
    return;
  }

  if (!odom_received_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "Odometry not received yet, skipping scan callback");
    return;
  }

  // 移動判定
  if (!shouldUpdate()) {
    return;
  }

  // オドメトリ変化量を計算
  double dx, dy, dtheta;
  if (!calculateOdomDelta(dx, dy, dtheta)) {
    return;
  }

  // 動作更新
  pf_->motionUpdate(dx, dy, dtheta);

  // LaserScanを点群に変換
  auto scan_points = convertScanToPoints(*msg);

  // 観測更新
  pf_->measurementUpdate(scan_points);

  // 出力をパブリッシュ
  publishMclPose();
  publishLikelihood();
  publishMapToOdomTF();

  // リサンプリング
  pf_->resample();

  // パーティクルクラウドをパブリッシュ
  publishParticleCloud();

  // 更新位置を保存
  last_update_x_ = current_odom_.pose.pose.position.x;
  last_update_y_ = current_odom_.pose.pose.position.y;
  last_update_theta_ = getYawFromQuaternion(current_odom_.pose.pose.orientation);

  if (!initialized_) {
    initialized_ = true;
    RCLCPP_INFO(this->get_logger(), "MCL initialized");
  }
}

void MCLNode::initialposeCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "Initial pose received");

  double x = msg->pose.pose.position.x;
  double y = msg->pose.pose.position.y;
  double theta = getYawFromQuaternion(msg->pose.pose.orientation);

  // 共分散から標準偏差を取得
  double cov_x = std::sqrt(msg->pose.covariance[0]);
  double cov_y = std::sqrt(msg->pose.covariance[7]);
  double cov_theta = std::sqrt(msg->pose.covariance[35]);

  // 共分散が0の場合はデフォルト値を使用
  if (cov_x < 1e-6) cov_x = 0.5;
  if (cov_y < 1e-6) cov_y = 0.5;
  if (cov_theta < 1e-6) cov_theta = 0.2;

  pf_->initializeWithCovariance(x, y, theta, cov_x, cov_y, cov_theta, particle_count_);

  // 更新位置をリセット
  if (odom_received_) {
    last_update_x_ = current_odom_.pose.pose.position.x;
    last_update_y_ = current_odom_.pose.pose.position.y;
    last_update_theta_ = getYawFromQuaternion(current_odom_.pose.pose.orientation);
  }

  initialized_ = false;

  // パーティクルクラウドをパブリッシュ
  publishParticleCloud();
}

void MCLNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  last_odom_ = current_odom_;
  current_odom_ = *msg;

  if (!odom_received_) {
    last_odom_ = current_odom_;
    last_update_x_ = current_odom_.pose.pose.position.x;
    last_update_y_ = current_odom_.pose.pose.position.y;
    last_update_theta_ = getYawFromQuaternion(current_odom_.pose.pose.orientation);
    odom_received_ = true;
  }
}

void MCLNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  last_imu_ = *msg;
  imu_received_ = true;
}

// ==================== Publisher関数 ====================

void MCLNode::publishMclPose()
{
  double mean_x, mean_y, mean_theta;
  pf_->getMeanPose(mean_x, mean_y, mean_theta);

  auto cov3x3 = pf_->getCovariance();

  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = this->now();
  pose_msg.header.frame_id = map_frame_;

  pose_msg.pose.pose.position.x = mean_x;
  pose_msg.pose.pose.position.y = mean_y;
  pose_msg.pose.pose.position.z = 0.0;
  pose_msg.pose.pose.orientation = createQuaternionFromYaw(mean_theta);

  // 3x3共分散を6x6に拡張
  // [xx, xy, xz, xR, xP, xY]
  // [yx, yy, yz, yR, yP, yY]
  // [zx, zy, zz, zR, zP, zY]
  // [Rx, Ry, Rz, RR, RP, RY]
  // [Px, Py, Pz, PR, PP, PY]
  // [Yx, Yy, Yz, YR, YP, YY]
  std::fill(pose_msg.pose.covariance.begin(), pose_msg.pose.covariance.end(), 0.0);
  pose_msg.pose.covariance[0] = cov3x3[0];   // xx
  pose_msg.pose.covariance[1] = cov3x3[1];   // xy
  pose_msg.pose.covariance[5] = cov3x3[2];   // xY
  pose_msg.pose.covariance[6] = cov3x3[3];   // yx
  pose_msg.pose.covariance[7] = cov3x3[4];   // yy
  pose_msg.pose.covariance[11] = cov3x3[5];  // yY
  pose_msg.pose.covariance[30] = cov3x3[6];  // Yx
  pose_msg.pose.covariance[31] = cov3x3[7];  // Yy
  pose_msg.pose.covariance[35] = cov3x3[8];  // YY

  mcl_pose_pub_->publish(pose_msg);
}

void MCLNode::publishLikelihood()
{
  std_msgs::msg::Float32 likelihood_msg;
  likelihood_msg.data = static_cast<float>(pf_->getMarginalLikelihood());
  mcl_likelihood_pub_->publish(likelihood_msg);
}

void MCLNode::publishParticleCloud()
{
  const auto & particles = pf_->getParticles();

  geometry_msgs::msg::PoseArray pose_array;
  pose_array.header.stamp = this->now();
  pose_array.header.frame_id = map_frame_;

  pose_array.poses.reserve(particles.size());
  for (const auto & p : particles) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x;
    pose.position.y = p.y;
    pose.position.z = 0.0;
    pose.orientation = createQuaternionFromYaw(p.theta);
    pose_array.poses.push_back(pose);
  }

  particle_cloud_pub_->publish(pose_array);
}

void MCLNode::publishMapToOdomTF()
{
  // 推定姿勢を取得
  double mcl_x, mcl_y, mcl_theta;
  pf_->getMeanPose(mcl_x, mcl_y, mcl_theta);

  // 現在のオドメトリ姿勢を取得
  double odom_x = current_odom_.pose.pose.position.x;
  double odom_y = current_odom_.pose.pose.position.y;
  double odom_theta = getYawFromQuaternion(current_odom_.pose.pose.orientation);

  // map -> odom の変換を計算
  // mcl_pose = map_to_odom * odom_pose
  // map_to_odom = mcl_pose * odom_pose^-1
  double cos_odom = std::cos(odom_theta);
  double sin_odom = std::sin(odom_theta);

  double map_to_odom_x = mcl_x - (odom_x * std::cos(mcl_theta - odom_theta) -
    odom_y * std::sin(mcl_theta - odom_theta));
  double map_to_odom_y = mcl_y - (odom_x * std::sin(mcl_theta - odom_theta) +
    odom_y * std::cos(mcl_theta - odom_theta));
  double map_to_odom_theta = mcl_theta - odom_theta;

  // 正しい変換の計算
  // map -> odom の変換は、odom座標系の原点がmap座標系でどこにあるか
  double cos_mcl = std::cos(mcl_theta);
  double sin_mcl = std::sin(mcl_theta);
  
  // odom座標系でのロボット位置をmap座標系に変換した結果がmcl_poseになる
  // T_map_odom * T_odom_base = T_map_base
  // T_map_odom = T_map_base * T_odom_base^-1
  
  // T_odom_base^-1
  double inv_odom_x = -(odom_x * cos_odom + odom_y * sin_odom);
  double inv_odom_y = -(-odom_x * sin_odom + odom_y * cos_odom);
  double inv_odom_theta = -odom_theta;
  
  // T_map_base * T_odom_base^-1
  map_to_odom_theta = mcl_theta + inv_odom_theta;
  map_to_odom_x = mcl_x + inv_odom_x * cos_mcl - inv_odom_y * sin_mcl;
  map_to_odom_y = mcl_y + inv_odom_x * sin_mcl + inv_odom_y * cos_mcl;

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = this->now();
  transform.header.frame_id = map_frame_;
  transform.child_frame_id = odom_frame_;
  transform.transform.translation.x = map_to_odom_x;
  transform.transform.translation.y = map_to_odom_y;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation = createQuaternionFromYaw(map_to_odom_theta);

  tf_broadcaster_->sendTransform(transform);
}

// ==================== ユーティリティ関数 ====================

bool MCLNode::calculateOdomDelta(double & dx, double & dy, double & dtheta)
{
  // 現在と前回のオドメトリから変化量を計算
  double curr_x = current_odom_.pose.pose.position.x;
  double curr_y = current_odom_.pose.pose.position.y;
  double curr_theta = getYawFromQuaternion(current_odom_.pose.pose.orientation);

  double prev_x = last_odom_.pose.pose.position.x;
  double prev_y = last_odom_.pose.pose.position.y;
  double prev_theta = getYawFromQuaternion(last_odom_.pose.pose.orientation);

  // ワールド座標系での変化量
  double delta_x_world = curr_x - prev_x;
  double delta_y_world = curr_y - prev_y;
  double delta_theta_world = curr_theta - prev_theta;

  // 角度を正規化
  while (delta_theta_world > M_PI) delta_theta_world -= 2.0 * M_PI;
  while (delta_theta_world < -M_PI) delta_theta_world += 2.0 * M_PI;

  // IMU融合（回転成分をIMUで補正）
  if (imu_fusion_ && imu_received_) {
    // IMUからyaw角速度を取得して積分（簡易実装）
    // 実際にはより高度な融合が必要
    // ここではオドメトリの回転成分をそのまま使用
  }

  // ロボット座標系での変化量に変換
  double cos_prev = std::cos(prev_theta);
  double sin_prev = std::sin(prev_theta);
  dx = delta_x_world * cos_prev + delta_y_world * sin_prev;
  dy = -delta_x_world * sin_prev + delta_y_world * cos_prev;
  dtheta = delta_theta_world;

  return true;
}

bool MCLNode::shouldUpdate()
{
  if (!odom_received_) {
    return false;
  }

  double curr_x = current_odom_.pose.pose.position.x;
  double curr_y = current_odom_.pose.pose.position.y;
  double curr_theta = getYawFromQuaternion(current_odom_.pose.pose.orientation);

  double delta_x = curr_x - last_update_x_;
  double delta_y = curr_y - last_update_y_;
  double delta_theta = curr_theta - last_update_theta_;

  // 角度を正規化
  while (delta_theta > M_PI) delta_theta -= 2.0 * M_PI;
  while (delta_theta < -M_PI) delta_theta += 2.0 * M_PI;

  double delta_dist = std::sqrt(delta_x * delta_x + delta_y * delta_y);

  return (delta_dist >= update_min_d_) || (std::abs(delta_theta) >= update_min_a_);
}

std::vector<std::pair<double, double>> MCLNode::convertScanToPoints(
  const sensor_msgs::msg::LaserScan & scan)
{
  std::vector<std::pair<double, double>> points;
  points.reserve(scan.ranges.size());

  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    double range = scan.ranges[i];

    // 有効な距離データのみ使用
    if (range < scan.range_min || range > scan.range_max || std::isnan(range) || std::isinf(range)) {
      continue;
    }

    double angle = scan.angle_min + i * scan.angle_increment;
    double x = range * std::cos(angle);
    double y = range * std::sin(angle);

    points.emplace_back(x, y);
  }

  return points;
}

double MCLNode::getYawFromQuaternion(const geometry_msgs::msg::Quaternion & quat) const
{
  // Quaternionからyaw角を抽出
  double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
  double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

geometry_msgs::msg::Quaternion MCLNode::createQuaternionFromYaw(double yaw) const
{
  geometry_msgs::msg::Quaternion quat;
  quat.x = 0.0;
  quat.y = 0.0;
  quat.z = std::sin(yaw / 2.0);
  quat.w = std::cos(yaw / 2.0);
  return quat;
}

}  // namespace mcl

// main関数
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mcl::MCLNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
