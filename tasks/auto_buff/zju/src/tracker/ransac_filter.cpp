#include "buff_algo/tracker/ransac_filter.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <limits>
#include <stdexcept>

namespace buff_algo {

RansacSineFitter::RansacSineFitter(
    int max_iterations,
    double threshold,
    double min_omega,
    double max_omega,
    double min_amplitude,
    double max_amplitude
):
    max_iterations_(max_iterations),
    threshold_(threshold),
    min_omega_(min_omega),
    max_omega_(max_omega),
    min_amplitude_(min_amplitude),
    max_amplitude_(max_amplitude),
    gen_(std::random_device {}()) {
    if (max_iterations <= 0 || !std::isfinite(threshold) || threshold <= 0 ||
        !std::isfinite(min_omega) || !std::isfinite(max_omega) ||
        min_omega <= 0 || max_omega < min_omega ||
        !std::isfinite(min_amplitude) || !std::isfinite(max_amplitude) ||
        min_amplitude <= 0 || max_amplitude < min_amplitude)
        throw std::invalid_argument("Invalid RANSAC speed fitting parameters");
}

void RansacSineFitter::reset() {
    fit_data_.clear();
    best_result_ = Result{};
    has_t0_ = false;
    t0_ = 0.0;
}

void RansacSineFitter::add_data(double t, double v) {
    if (!std::isfinite(t) || !std::isfinite(v)) return;
    if (has_t0_ && !fit_data_.empty() &&
        (t <= t0_ + fit_data_.back().first || t - t0_ - fit_data_.back().first > 5))
        reset();
    if (!has_t0_) {
        t0_ = t;
        has_t0_ = true;
    }
    double t_rel = t - t0_;
    fit_data_.emplace_back(std::make_pair(t_rel, v));
    if (fit_data_.size() > 300) fit_data_.pop_front();
}

void RansacSineFitter::fit() {
    if (fit_data_.size() < 3) {
        best_result_ = Result{};
        return;
    }

    // 历史模型必须在当前窗口重新评分；不能拿旧窗口的 300 内点锁住模型。
    double best_error = std::numeric_limits<double>::infinity();
    if (best_result_.inliers > 0)
        best_result_.inliers = evaluate_inliers(best_result_.A, best_result_.omega,
            best_result_.phi, best_result_.C, &best_error);

    std::uniform_real_distribution<double> omega_dist(min_omega_, max_omega_);
    std::vector<size_t> indices(fit_data_.size());
    std::iota(indices.begin(), indices.end(), 0);

    for (int iter = 0; iter < max_iterations_; ++iter) {
        std::shuffle(indices.begin(), indices.end(), gen_);

        std::vector<std::pair<double, double>> sample;
        for (int i = 0; i < 3; ++i) {
            sample.push_back(fit_data_[indices[i]]);
        }

        double omega = omega_dist(gen_);
        Eigen::Vector3d params;
        if (!fit_partial_model(sample, omega, params))
            continue;

        double A1 = params(0);
        double A2 = params(1);
        double C = params(2);

        double A = std::sqrt(A1 * A1 + A2 * A2);
        double phi = std::atan2(A2, A1);

        if (!params.allFinite() || A < min_amplitude_ || A > max_amplitude_) {
            continue;
        }

        double error;
        int inlier_count = evaluate_inliers(A, omega, phi, C, &error);

        if (inlier_count > best_result_.inliers ||
            (inlier_count == best_result_.inliers && error < best_error)) {
            best_result_.A = A;
            best_result_.omega = omega;
            best_result_.phi = phi;
            best_result_.C = C;
            best_result_.inliers = inlier_count;
            best_error = error;
        }
    }

}

bool RansacSineFitter::fit_partial_model(
    const std::vector<std::pair<double, double>>& sample,
    double omega,
    Eigen::Vector3d& params
) {
    Eigen::MatrixXd X(sample.size(), 3);
    Eigen::VectorXd Y(sample.size());

    for (size_t i = 0; i < sample.size(); ++i) {
        double t = sample[i].first;
        double y = sample[i].second;
        X(i, 0) = std::sin(omega * t);
        X(i, 1) = std::cos(omega * t);
        X(i, 2) = 1.0;
        Y(i) = y;
    }

    try {
        params = X.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(Y);
        return true;
    } catch (...) {
        return false;
    }
}

int RansacSineFitter::evaluate_inliers(double A, double omega, double phi, double C, double* squared_error) {
    int count = 0;
    if (squared_error) *squared_error = 0;
    for (const auto& p: fit_data_) {
        double t = p.first;
        double y = p.second;
        double pred = A * std::sin(omega * t + phi) + C;
        const double error = y - pred;
        if (std::abs(error) < threshold_) {
            ++count;
            if (squared_error) *squared_error += error * error;
        }
    }
    return count;
}

} // namespace buff_algo
