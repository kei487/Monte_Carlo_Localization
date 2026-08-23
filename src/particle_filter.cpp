/**
 * @file particle_filter.cpp
 * @brief パーティクルフィルタアルゴリズムの実装
 */

#include "Monte_Carlo_Localization/particle_filter.hpp"

#include <algorithm>
#include <numeric>
#include <cmath>

namespace mcl
{

ParticleFilter::ParticleFilter()
: map_set_(false),
  alpha_1_(0.2),
  alpha_2_(0.2),
  alpha_3_(0.2),
  alpha_4_(0.2),
  laser_sigma_hit_(0.2),
  marginal_likelihood_(0.0)
{
  // 乱数生成器を初期化（ランダムシードを使用）
  std::random_device rd;
  random_generator_.seed(rd());
}

// ==================== 初期化 ====================

void ParticleFilter::initialize(double x, double y, double theta, int particle_count)
{
  // デフォルトの標準偏差で初期化
  initializeWithCovariance(x, y, theta, 0.5, 0.5, 0.2, particle_count);
}

void ParticleFilter::initializeWithCovariance(
  double x, double y, double theta,
  double cov_x, double cov_y, double cov_theta,
  int particle_count)
{
  particles_.clear();
  particles_.reserve(particle_count);

  std::normal_distribution<double> dist_x(x, cov_x);
  std::normal_distribution<double> dist_y(y, cov_y);
  std::normal_distribution<double> dist_theta(theta, cov_theta);

  double initial_weight = 1.0 / static_cast<double>(particle_count);

  for (int i = 0; i < particle_count; ++i) {
    Particle p;
    p.x = dist_x(random_generator_);
    p.y = dist_y(random_generator_);
    p.theta = normalizeAngle(dist_theta(random_generator_));
    p.weight = initial_weight;
    particles_.push_back(p);
  }

  marginal_likelihood_ = 0.0;
}

// ==================== アルゴリズム ====================

void ParticleFilter::motionUpdate(double delta_x, double delta_y, double delta_theta)
{
  if (particles_.empty()) {
    return;
  }

  // オドメトリ動作モデル
  // delta_x, delta_y はロボット座標系での移動量
  double delta_trans = std::sqrt(delta_x * delta_x + delta_y * delta_y);
  double delta_rot1 = std::atan2(delta_y, delta_x);
  double delta_rot2 = normalizeAngle(delta_theta - delta_rot1);

  // 移動量がほぼゼロの場合はノイズのみ追加
  if (delta_trans < 1e-6) {
    delta_rot1 = 0.0;
    delta_rot2 = delta_theta;
  }

  for (auto & p : particles_) {
    // ノイズを付加した動作量を計算
    double noise_rot1 = sampleGaussian(
      0.0, alpha_1_ * std::abs(delta_rot1) + alpha_2_ * delta_trans);
    double noise_trans = sampleGaussian(
      0.0, alpha_3_ * delta_trans + alpha_4_ * (std::abs(delta_rot1) + std::abs(delta_rot2)));
    double noise_rot2 = sampleGaussian(
      0.0, alpha_1_ * std::abs(delta_rot2) + alpha_2_ * delta_trans);

    double hat_rot1 = delta_rot1 + noise_rot1;
    double hat_trans = delta_trans + noise_trans;
    double hat_rot2 = delta_rot2 + noise_rot2;

    // パーティクルを移動
    p.x += hat_trans * std::cos(p.theta + hat_rot1);
    p.y += hat_trans * std::sin(p.theta + hat_rot1);
    p.theta = normalizeAngle(p.theta + hat_rot1 + hat_rot2);
  }
}

void ParticleFilter::measurementUpdate(
  const std::vector<std::pair<double, double>> & scan_points)
{
  if (particles_.empty() || !map_set_ || scan_points.empty()) {
    return;
  }

  double weight_sum = 0.0;
  double max_weight = 0.0;

  for (auto & p : particles_) {
    double likelihood = calculateLikelihood(p, scan_points);
    p.weight *= likelihood;
    weight_sum += p.weight;
    max_weight = std::max(max_weight, p.weight);
  }

  // 重みの正規化
  if (weight_sum > 0.0) {
    for (auto & p : particles_) {
      p.weight /= weight_sum;
    }
    // 周辺尤度を保存（正規化前の重みの合計 / パーティクル数）
    marginal_likelihood_ = weight_sum / static_cast<double>(particles_.size());
  } else {
    // 全ての重みがゼロの場合は均等にリセット
    double uniform_weight = 1.0 / static_cast<double>(particles_.size());
    for (auto & p : particles_) {
      p.weight = uniform_weight;
    }
    marginal_likelihood_ = 0.0;
  }
}

void ParticleFilter::resample()
{
  if (particles_.empty()) {
    return;
  }

  int n = static_cast<int>(particles_.size());
  std::vector<Particle> new_particles;
  new_particles.reserve(n);

  // 低分散リサンプリング
  std::uniform_real_distribution<double> dist(0.0, 1.0 / n);
  double r = dist(random_generator_);
  double c = particles_[0].weight;
  int i = 0;

  for (int m = 0; m < n; ++m) {
    double u = r + static_cast<double>(m) / n;
    while (u > c && i < n - 1) {
      ++i;
      c += particles_[i].weight;
    }
    new_particles.push_back(particles_[i]);
  }

  // 重みをリセット
  double uniform_weight = 1.0 / static_cast<double>(n);
  for (auto & p : new_particles) {
    p.weight = uniform_weight;
  }

  particles_ = std::move(new_particles);
}

// ==================== 出力 ====================

void ParticleFilter::getMeanPose(double & x, double & y, double & theta) const
{
  if (particles_.empty()) {
    x = 0.0;
    y = 0.0;
    theta = 0.0;
    return;
  }

  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_sin = 0.0;
  double sum_cos = 0.0;

  for (const auto & p : particles_) {
    sum_x += p.weight * p.x;
    sum_y += p.weight * p.y;
    sum_sin += p.weight * std::sin(p.theta);
    sum_cos += p.weight * std::cos(p.theta);
  }

  x = sum_x;
  y = sum_y;
  theta = std::atan2(sum_sin, sum_cos);
}

std::array<double, 9> ParticleFilter::getCovariance() const
{
  std::array<double, 9> cov = {0.0};

  if (particles_.empty()) {
    return cov;
  }

  // 平均姿勢を取得
  double mean_x, mean_y, mean_theta;
  getMeanPose(mean_x, mean_y, mean_theta);

  // 共分散行列を計算
  double cov_xx = 0.0, cov_xy = 0.0, cov_xt = 0.0;
  double cov_yy = 0.0, cov_yt = 0.0;
  double cov_tt = 0.0;

  for (const auto & p : particles_) {
    double dx = p.x - mean_x;
    double dy = p.y - mean_y;
    double dt = normalizeAngle(p.theta - mean_theta);

    cov_xx += p.weight * dx * dx;
    cov_xy += p.weight * dx * dy;
    cov_xt += p.weight * dx * dt;
    cov_yy += p.weight * dy * dy;
    cov_yt += p.weight * dy * dt;
    cov_tt += p.weight * dt * dt;
  }

  // 3x3行列（行優先）
  // [cov_xx, cov_xy, cov_xt]
  // [cov_xy, cov_yy, cov_yt]
  // [cov_xt, cov_yt, cov_tt]
  cov[0] = cov_xx;
  cov[1] = cov_xy;
  cov[2] = cov_xt;
  cov[3] = cov_xy;
  cov[4] = cov_yy;
  cov[5] = cov_yt;
  cov[6] = cov_xt;
  cov[7] = cov_yt;
  cov[8] = cov_tt;

  return cov;
}

double ParticleFilter::getMarginalLikelihood() const
{
  return marginal_likelihood_;
}

const std::vector<Particle> & ParticleFilter::getParticles() const
{
  return particles_;
}

// ==================== 設定 ====================

void ParticleFilter::setMap(const MapInfo & map)
{
  map_ = map;
  map_set_ = true;
}

void ParticleFilter::setMotionNoiseParams(double a1, double a2, double a3, double a4)
{
  alpha_1_ = a1;
  alpha_2_ = a2;
  alpha_3_ = a3;
  alpha_4_ = a4;
}

void ParticleFilter::setLaserSigmaHit(double sigma)
{
  laser_sigma_hit_ = sigma;
}

bool ParticleFilter::hasMap() const
{
  return map_set_;
}

// ==================== 内部ユーティリティ ====================

std::pair<int, int> ParticleFilter::worldToGrid(double x, double y) const
{
  int gx = static_cast<int>((x - map_.origin_x) / map_.resolution);
  int gy = static_cast<int>((y - map_.origin_y) / map_.resolution);
  return {gx, gy};
}

bool ParticleFilter::isOccupied(int gx, int gy) const
{
  if (!isInMap(gx, gy)) {
    return false;
  }
  int index = gy * static_cast<int>(map_.width) + gx;
  // 占有格子: 100 が障害物、0 が空き、-1 が未知
  return map_.data[index] > 50;
}

bool ParticleFilter::isInMap(int gx, int gy) const
{
  return gx >= 0 && gx < static_cast<int>(map_.width) &&
         gy >= 0 && gy < static_cast<int>(map_.height);
}

double ParticleFilter::calculateLikelihood(
  const Particle & particle,
  const std::vector<std::pair<double, double>> & scan_points) const
{
  double likelihood = 1.0;
  int hit_count = 0;

  double cos_theta = std::cos(particle.theta);
  double sin_theta = std::sin(particle.theta);

  for (const auto & point : scan_points) {
    // スキャン点をワールド座標に変換
    double world_x = particle.x + point.first * cos_theta - point.second * sin_theta;
    double world_y = particle.y + point.first * sin_theta + point.second * cos_theta;

    // グリッド座標に変換
    auto [gx, gy] = worldToGrid(world_x, world_y);

    // マップ上で障害物と一致するかチェック
    if (isInMap(gx, gy) && isOccupied(gx, gy)) {
      ++hit_count;
    }
  }

  // 尤度: マッチしたスキャン点の割合
  if (!scan_points.empty()) {
    double match_ratio = static_cast<double>(hit_count) / static_cast<double>(scan_points.size());
    // ガウス分布による尤度（マッチ率が高いほど高尤度）
    likelihood = std::exp(-0.5 * std::pow((1.0 - match_ratio) / laser_sigma_hit_, 2));
  }

  // 尤度が極端に小さくならないように下限を設定
  return std::max(likelihood, 1e-10);
}

double ParticleFilter::normalizeAngle(double angle) const
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

double ParticleFilter::sampleGaussian(double mean, double stddev)
{
  if (stddev < 1e-10) {
    return mean;
  }
  std::normal_distribution<double> dist(mean, stddev);
  return dist(random_generator_);
}

}  // namespace mcl

