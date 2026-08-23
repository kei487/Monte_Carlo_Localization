/**
 * @file mcl_node.hpp
 * @brief MCLノード（ROS 2インターフェース）
 */

#ifndef MONTE_CARLO_LOCALIZATION__MCL_NODE_HPP_
#define MONTE_CARLO_LOCALIZATION__MCL_NODE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/float32.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/utils.h"

#include "Monte_Carlo_Localization/particle_filter.hpp"

namespace mcl
{

/**
 * @brief MCLノードクラス
 */
class MCLNode : public rclcpp::Node
{
public:
  /**
   * @brief コンストラクタ
   * @param options ノードオプション
   */
  explicit MCLNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief デストラクタ
   */
  ~MCLNode() = default;

private:
  // ==================== コールバック関数 ====================

  /**
   * @brief 地図コールバック
   * @param msg 地図メッセージ
   */
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  /**
   * @brief LaserScanコールバック（メイン処理トリガー）
   * @param msg LaserScanメッセージ
   */
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  /**
   * @brief 初期姿勢コールバック
   * @param msg 初期姿勢メッセージ
   */
  void initialposeCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  /**
   * @brief オドメトリコールバック
   * @param msg オドメトリメッセージ
   */
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief IMUコールバック
   * @param msg IMUメッセージ
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  // ==================== Publisher関数 ====================

  /**
   * @brief 推定姿勢をパブリッシュ
   */
  void publishMclPose();

  /**
   * @brief 尤度をパブリッシュ
   */
  void publishLikelihood();

  /**
   * @brief パーティクルクラウドをパブリッシュ
   */
  void publishParticleCloud();

  /**
   * @brief map → odom のTFをブロードキャスト
   */
  void publishMapToOdomTF();

  // ==================== ユーティリティ関数 ====================

  /**
   * @brief パラメータを宣言・読み込み
   */
  void declareParameters();

  /**
   * @brief オドメトリの変化量を計算
   * @param[out] dx X方向の変化量（ロボット座標系）[m]
   * @param[out] dy Y方向の変化量（ロボット座標系）[m]
   * @param[out] dtheta 回転の変化量 [rad]
   * @return 計算成功ならtrue
   */
  bool calculateOdomDelta(double & dx, double & dy, double & dtheta);

  /**
   * @brief フィルタ更新が必要か判定
   * @return 更新が必要ならtrue
   */
  bool shouldUpdate();

  /**
   * @brief LaserScanメッセージを点群に変換
   * @param scan LaserScanメッセージ
   * @return スキャン点群（ロボット座標系での x, y）
   */
  std::vector<std::pair<double, double>> convertScanToPoints(
    const sensor_msgs::msg::LaserScan & scan);

  /**
   * @brief Quaternionからyaw角を取得
   * @param quat Quaternion
   * @return yaw角 [rad]
   */
  double getYawFromQuaternion(const geometry_msgs::msg::Quaternion & quat) const;

  /**
   * @brief yaw角からQuaternionを生成
   * @param yaw yaw角 [rad]
   * @return Quaternion
   */
  geometry_msgs::msg::Quaternion createQuaternionFromYaw(double yaw) const;

  // ==================== メンバ変数 ====================

  // パーティクルフィルタ
  std::unique_ptr<ParticleFilter> pf_;

  // Subscribers
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr mcl_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particle_cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr mcl_likelihood_pub_;

  // TF
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // パラメータ
  int particle_count_;
  double initial_pose_x_;
  double initial_pose_y_;
  double initial_pose_a_;
  double update_min_d_;
  double update_min_a_;
  double alpha_1_;
  double alpha_2_;
  double alpha_3_;
  double alpha_4_;
  double laser_sigma_hit_;
  bool imu_fusion_;

  // フレームID
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;

  // 状態管理
  bool map_received_;
  bool odom_received_;
  bool initialized_;

  // 前回のオドメトリ
  nav_msgs::msg::Odometry last_odom_;
  nav_msgs::msg::Odometry current_odom_;

  // 前回のIMUデータ
  sensor_msgs::msg::Imu last_imu_;
  bool imu_received_;

  // 前回の更新時のオドメトリ（移動判定用）
  double last_update_x_;
  double last_update_y_;
  double last_update_theta_;
};

}  // namespace mcl

#endif  // MONTE_CARLO_LOCALIZATION__MCL_NODE_HPP_

