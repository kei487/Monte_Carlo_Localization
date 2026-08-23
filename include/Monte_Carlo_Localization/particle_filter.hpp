/**
 * @file particle_filter.hpp
 * @brief パーティクルフィルタアルゴリズム（ROS非依存）
 */

#ifndef MONTE_CARLO_LOCALIZATION__PARTICLE_FILTER_HPP_
#define MONTE_CARLO_LOCALIZATION__PARTICLE_FILTER_HPP_

#include <vector>
#include <array>
#include <random>
#include <cstdint>
#include <utility>
#include <cmath>

namespace mcl
{

/**
 * @brief パーティクル構造体
 */
struct Particle
{
  double x;       ///< X座標 [m]
  double y;       ///< Y座標 [m]
  double theta;   ///< Yaw角 [rad]
  double weight;  ///< 重み
};

/**
 * @brief 地図情報構造体（ROS非依存）
 */
struct MapInfo
{
  std::vector<int8_t> data;  ///< 占有格子データ (-1: 未知, 0: 空き, 100: 障害物)
  double resolution;          ///< 解像度 [m/cell]
  double origin_x;            ///< 原点X [m]
  double origin_y;            ///< 原点Y [m]
  uint32_t width;             ///< 幅 [cells]
  uint32_t height;            ///< 高さ [cells]
};

/**
 * @brief パーティクルフィルタクラス
 */
class ParticleFilter
{
public:
  /**
   * @brief コンストラクタ
   */
  ParticleFilter();

  /**
   * @brief デストラクタ
   */
  ~ParticleFilter() = default;

  // ==================== 初期化 ====================

  /**
   * @brief パーティクルを初期化（デフォルトの分散で散布）
   * @param x 初期X座標 [m]
   * @param y 初期Y座標 [m]
   * @param theta 初期Yaw角 [rad]
   * @param particle_count パーティクル数
   */
  void initialize(double x, double y, double theta, int particle_count);

  /**
   * @brief パーティクルを初期化（共分散を指定して散布）
   * @param x 初期X座標 [m]
   * @param y 初期Y座標 [m]
   * @param theta 初期Yaw角 [rad]
   * @param cov_x X方向の標準偏差 [m]
   * @param cov_y Y方向の標準偏差 [m]
   * @param cov_theta Yaw角の標準偏差 [rad]
   * @param particle_count パーティクル数
   */
  void initializeWithCovariance(
    double x, double y, double theta,
    double cov_x, double cov_y, double cov_theta,
    int particle_count);

  // ==================== アルゴリズム ====================

  /**
   * @brief 動作更新（Prediction）
   * @param delta_x X方向の移動量（ロボット座標系）[m]
   * @param delta_y Y方向の移動量（ロボット座標系）[m]
   * @param delta_theta 回転量 [rad]
   */
  void motionUpdate(double delta_x, double delta_y, double delta_theta);

  /**
   * @brief 観測更新（Correction）
   * @param scan_points スキャン点群（ロボット座標系での x, y）
   */
  void measurementUpdate(const std::vector<std::pair<double, double>> & scan_points);

  /**
   * @brief リサンプリング（低分散リサンプリング）
   */
  void resample();

  // ==================== 出力 ====================

  /**
   * @brief 重み付き平均姿勢を取得
   * @param[out] x 平均X座標 [m]
   * @param[out] y 平均Y座標 [m]
   * @param[out] theta 平均Yaw角 [rad]
   */
  void getMeanPose(double & x, double & y, double & theta) const;

  /**
   * @brief 共分散行列を取得（3x3: x, y, theta）
   * @return 共分散行列（行優先で格納）
   */
  std::array<double, 9> getCovariance() const;

  /**
   * @brief 周辺尤度を取得
   * @return 周辺尤度（重みの平均）
   */
  double getMarginalLikelihood() const;

  /**
   * @brief パーティクル群を取得
   * @return パーティクルのベクタ
   */
  const std::vector<Particle> & getParticles() const;

  // ==================== 設定 ====================

  /**
   * @brief 地図を設定
   * @param map 地図情報
   */
  void setMap(const MapInfo & map);

  /**
   * @brief 動作モデルのノイズパラメータを設定
   * @param a1 回転→回転のノイズ係数
   * @param a2 並進→回転のノイズ係数
   * @param a3 並進→並進のノイズ係数
   * @param a4 回転→並進のノイズ係数
   */
  void setMotionNoiseParams(double a1, double a2, double a3, double a4);

  /**
   * @brief レーザーセンサモデルのパラメータを設定
   * @param sigma ガウス分布の標準偏差 [m]
   */
  void setLaserSigmaHit(double sigma);

  /**
   * @brief 地図が設定済みか確認
   * @return 設定済みならtrue
   */
  bool hasMap() const;

private:
  // ==================== 内部ユーティリティ ====================

  /**
   * @brief ワールド座標をグリッドインデックスに変換
   * @param x ワールドX座標 [m]
   * @param y ワールドY座標 [m]
   * @return グリッドインデックス (gx, gy)
   */
  std::pair<int, int> worldToGrid(double x, double y) const;

  /**
   * @brief 指定グリッドが障害物かどうかを判定
   * @param gx グリッドX座標
   * @param gy グリッドY座標
   * @return 障害物ならtrue
   */
  bool isOccupied(int gx, int gy) const;

  /**
   * @brief 指定グリッドがマップ範囲内かどうかを判定
   * @param gx グリッドX座標
   * @param gy グリッドY座標
   * @return 範囲内ならtrue
   */
  bool isInMap(int gx, int gy) const;

  /**
   * @brief 単一パーティクルの尤度を計算
   * @param particle パーティクル
   * @param scan_points スキャン点群
   * @return 尤度
   */
  double calculateLikelihood(
    const Particle & particle,
    const std::vector<std::pair<double, double>> & scan_points) const;

  /**
   * @brief 角度を -π 〜 π に正規化
   * @param angle 角度 [rad]
   * @return 正規化された角度 [rad]
   */
  double normalizeAngle(double angle) const;

  /**
   * @brief ガウス分布に従う乱数を生成
   * @param mean 平均
   * @param stddev 標準偏差
   * @return 乱数値
   */
  double sampleGaussian(double mean, double stddev);

  // ==================== メンバ変数 ====================

  std::vector<Particle> particles_;  ///< パーティクル群
  MapInfo map_;                       ///< 地図情報
  bool map_set_;                      ///< 地図設定済みフラグ

  // 動作モデルのノイズパラメータ
  double alpha_1_;  ///< 回転→回転
  double alpha_2_;  ///< 並進→回転
  double alpha_3_;  ///< 並進→並進
  double alpha_4_;  ///< 回転→並進

  // センサモデルのパラメータ
  double laser_sigma_hit_;  ///< ガウス分布の標準偏差 [m]

  // 乱数生成器
  std::mt19937 random_generator_;

  // リサンプリング前の周辺尤度を保持
  double marginal_likelihood_;
};

}  // namespace mcl

#endif  // MONTE_CARLO_LOCALIZATION__PARTICLE_FILTER_HPP_

