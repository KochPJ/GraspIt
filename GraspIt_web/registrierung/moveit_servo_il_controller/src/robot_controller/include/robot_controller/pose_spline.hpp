#pragma once

// Catmull-Rom pose interpolation with an analytic derivative, plus the
// projection used to drive the spline phase.
//
// Both are deliberately free of any ROS node state so they can be exercised
// standalone (see scripts/fake_trajectory_pub.py, and a future gtest).
//
// UNITS: this class is TIME-FREE. velocityAt() returns metres per *index unit*
// and angularVelocityAt() returns radians per *index unit*. The caller divides
// by the trajectory's seconds-per-waypoint to get m/s and rad/s. That keeps the
// timebase in exactly one place in the node and lets the spline be tested with
// no notion of time at all.
//
// CONVENTION: rotations follow the node's existing left/spatial convention,
// q_err = q_desired * q_current.inverse(), matching the twist published in the
// base frame.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace robot_controller
{

/// Rotation vector of q (quaternion log), shortest path. Returns axis * angle.
inline tf2::Vector3 quaternionToAxisAngle(const tf2::Quaternion& q)
{
  tf2::Quaternion qn = q.normalized();

  // q and -q are the same rotation; canonicalising to w >= 0 picks the short way.
  if (qn.w() < 0.0) {
    qn = tf2::Quaternion(-qn.x(), -qn.y(), -qn.z(), -qn.w());
  }

  const tf2::Vector3 v(qn.x(), qn.y(), qn.z());
  const double norm_v = v.length();

  if (norm_v < 1e-9) {
    return tf2::Vector3(0.0, 0.0, 0.0);
  }

  const double angle = 2.0 * std::atan2(norm_v, qn.w());
  return v.normalized() * angle;
}

/// Scale v down so its magnitude is at most max_norm. Direction-preserving:
/// clamping per-axis instead would turn a diagonal error into a different
/// direction, which matters once the output is a physical velocity.
inline tf2::Vector3 clampNorm(const tf2::Vector3& v, double max_norm)
{
  const double n = v.length();
  if (n > max_norm && n > 1e-12) {
    return v * (max_norm / n);
  }
  return v;
}

class PoseSpline
{
public:
  PoseSpline() = default;

  /// Primary, ROS-free entry point. Returns false (leaving the spline empty) if
  /// the inputs are mismatched or contain a non-finite value.
  bool rebuild(const std::vector<tf2::Vector3>& pos, const std::vector<tf2::Quaternion>& ori)
  {
    clear();

    if (pos.empty() || pos.size() != ori.size()) {
      return false;
    }

    for (std::size_t i = 0; i < pos.size(); ++i) {
      if (!isFinite(pos[i]) || !isFinite(ori[i])) {
        clear();
        return false;
      }
    }

    p_ = pos;

    // Sign canonicalisation. Neither producer guarantees a consistent
    // hemisphere (one goes through a matrix -> quaternion conversion whose sign
    // is arbitrary, the other through a rotation-vector conversion), and a
    // single flipped input sends the interpolation the long way round - a full
    // rotation swing on one segment. This is the cheapest guard in the file and
    // the most expensive bug it prevents.
    q_.resize(ori.size());
    q_[0] = ori[0].normalized();
    for (std::size_t i = 1; i < ori.size(); ++i) {
      tf2::Quaternion qi = ori[i].normalized();
      if (qi.dot(q_[i - 1]) < 0.0) {
        qi = tf2::Quaternion(-qi.x(), -qi.y(), -qi.z(), -qi.w());
      }
      q_[i] = qi;
    }

    buildTangents();
    return true;
  }

  /// Thin adapter for the wire format.
  bool rebuild(const geometry_msgs::msg::PoseArray& msg)
  {
    std::vector<tf2::Vector3> pos;
    std::vector<tf2::Quaternion> ori;
    pos.reserve(msg.poses.size());
    ori.reserve(msg.poses.size());

    for (const auto& pose : msg.poses) {
      pos.emplace_back(pose.position.x, pose.position.y, pose.position.z);
      ori.emplace_back(
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    }

    return rebuild(pos, ori);
  }

  void clear()
  {
    p_.clear();
    q_.clear();
    m_.clear();
  }

  bool empty() const { return p_.empty(); }
  std::size_t size() const { return p_.size(); }

  /// Largest valid spline parameter. 0.0 for a single-pose path.
  double maxIndex() const
  {
    return p_.empty() ? 0.0 : static_cast<double>(p_.size() - 1);
  }

  tf2::Vector3 positionAt(double s) const
  {
    if (p_.empty()) {
      return tf2::Vector3(0.0, 0.0, 0.0);
    }
    if (p_.size() == 1) {
      return p_[0];
    }

    std::size_t i = 0;
    double u = 0.0;
    locate(s, i, u);

    const double u2 = u * u;
    const double u3 = u2 * u;

    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;

    return p_[i] * h00 + m_[i] * h10 + p_[i + 1] * h01 + m_[i + 1] * h11;
  }

  /// d(position)/ds, i.e. metres per index unit.
  tf2::Vector3 velocityAt(double s) const
  {
    if (p_.size() < 2) {
      return tf2::Vector3(0.0, 0.0, 0.0);
    }

    std::size_t i = 0;
    double u = 0.0;
    locate(s, i, u);

    const double u2 = u * u;

    const double d00 = 6.0 * u2 - 6.0 * u;
    const double d10 = 3.0 * u2 - 4.0 * u + 1.0;
    const double d01 = -6.0 * u2 + 6.0 * u;
    const double d11 = 3.0 * u2 - 2.0 * u;

    return p_[i] * d00 + m_[i] * d10 + p_[i + 1] * d01 + m_[i + 1] * d11;
  }

  tf2::Quaternion orientationAt(double s) const
  {
    if (q_.empty()) {
      return tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
    }
    if (q_.size() == 1) {
      return q_[0];
    }

    std::size_t i = 0;
    double u = 0.0;
    locate(s, i, u);

    // Inputs were canonicalised into a common hemisphere at rebuild, so this is
    // the shortest arc regardless of how a given tf2 version implements slerp.
    return q_[i].slerp(q_[i + 1], u).normalized();
  }

  /// d(orientation)/ds as a rotation vector, i.e. radians per index unit.
  tf2::Vector3 angularVelocityAt(double s) const
  {
    if (q_.size() < 2) {
      return tf2::Vector3(0.0, 0.0, 0.0);
    }

    const double s_max = maxIndex();
    const double lo = std::clamp(s - kOmegaStep, 0.0, s_max);
    const double hi = std::clamp(s + kOmegaStep, 0.0, s_max);

    // Divide by the ACTUAL span, never by 2*kOmegaStep. At s = 0 and
    // s = maxIndex() one of the two samples clamps, and a fixed 2h denominator
    // would report exactly half the true rate at the two points this is
    // evaluated at most often - every chunk starts at s ~ 0, and short chunks
    // sit at the far clamp routinely.
    const double span = hi - lo;
    if (span < 1e-12) {
      return tf2::Vector3(0.0, 0.0, 0.0);
    }

    const tf2::Quaternion dq = orientationAt(hi) * orientationAt(lo).inverse();
    return quaternionToAxisAngle(dq) / span;
  }

private:
  static constexpr double kOmegaStep = 0.01;  // index units

  static bool isFinite(const tf2::Vector3& v)
  {
    return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
  }

  static bool isFinite(const tf2::Quaternion& q)
  {
    return std::isfinite(q.x()) && std::isfinite(q.y()) && std::isfinite(q.z()) &&
           std::isfinite(q.w());
  }

  void buildTangents()
  {
    const std::size_t n = p_.size();
    m_.assign(n, tf2::Vector3(0.0, 0.0, 0.0));

    if (n < 2) {
      return;
    }

    // One-sided differences at the ends, NOT the duplicate-endpoint rule
    // (P[-1] = P[0], which would give m_0 = 0.5*(P1-P0)). Duplicating halves the
    // endpoint tangent, so on a uniform straight path the feedforward reads 50%
    // low at s = 0 - and every chunk starts at s ~ 0, so that would inject a
    // systematic speed dip at chunk rate. With one-sided ends, a collinear
    // uniformly spaced path yields velocityAt(s) == spacing exactly, everywhere
    // including the end segments. It also makes n == 2 collapse algebraically to
    // a plain lerp and n == 3 need no special case.
    m_[0] = p_[1] - p_[0];
    m_[n - 1] = p_[n - 1] - p_[n - 2];

    for (std::size_t i = 1; i + 1 < n; ++i) {
      m_[i] = (p_[i + 1] - p_[i - 1]) * 0.5;
    }
  }

  /// Clamp s into range and split it into segment index + local parameter.
  void locate(double s, std::size_t& i, double& u) const
  {
    const double s_max = maxIndex();
    const double sc = std::isfinite(s) ? std::clamp(s, 0.0, s_max) : 0.0;

    double fi = std::floor(sc);
    if (fi > s_max - 1.0) {
      fi = std::max(0.0, s_max - 1.0);
    }

    i = static_cast<std::size_t>(fi);
    u = sc - fi;
  }

  std::vector<tf2::Vector3> p_;
  std::vector<tf2::Quaternion> q_;
  std::vector<tf2::Vector3> m_;
};

struct ProjectionResult
{
  double s = 0.0;
  double distance = 0.0;
  bool ill_conditioned = false;
};

/// Closest point on the spline to p, searched only within [s_lo, s_hi].
///
/// The bracket is the caller's business: a narrow forward window in steady
/// state, a wider one to re-acquire on a fresh chunk, the whole spline after an
/// override. Because the search never leaves the bracket, forward-only
/// monotonicity is guaranteed by construction rather than by a post-hoc clamp.
///
/// Minimising ||p(s) - p||^2 exactly would mean solving a quintic (the cubic's
/// derivative dotted with the cubic), which has no closed form, so this is a
/// coarse scan followed by golden-section refinement. Golden-section rather than
/// Newton: it is derivative-free, cannot step outside the bracket, does not
/// diverge where p'(s) ~ 0 (a dwell inside the chunk, which is a real case), and
/// terminates in a fixed number of steps - which is what a 100 Hz loop wants.
///
/// kRefine = 20 shrinks the sub-bracket by 0.618^20 ~ 7e-5, so even a full-span
/// re-acquire lands within ~2e-4 index units. That matters less for accuracy
/// than for jitter: the phase advances only ~0.01 index per 100 Hz tick, so a
/// residual anywhere near 1e-3 would be a visible fraction of one tick.
inline ProjectionResult projectOntoSpline(
  const PoseSpline& spline,
  const tf2::Vector3& p,
  double s_lo,
  double s_hi,
  double stationary_eps = 1e-4)
{
  ProjectionResult result;

  if (spline.empty()) {
    return result;
  }

  const double s_max = spline.maxIndex();
  s_lo = std::clamp(s_lo, 0.0, s_max);
  s_hi = std::clamp(s_hi, s_lo, s_max);

  constexpr int kCoarse = 8;  // kCoarse + 1 samples
  constexpr int kRefine = 20;

  std::array<double, kCoarse + 1> ss{};
  std::array<double, kCoarse + 1> dd{};
  std::array<tf2::Vector3, kCoarse + 1> pts{};

  int best_k = 0;
  for (int k = 0; k <= kCoarse; ++k) {
    ss[k] = (s_hi > s_lo)
              ? s_lo + (s_hi - s_lo) * (static_cast<double>(k) / kCoarse)
              : s_lo;
    pts[k] = spline.positionAt(ss[k]);
    dd[k] = (pts[k] - p).length2();
    if (dd[k] < dd[best_k]) {
      best_k = k;
    }
  }

  // How far the path itself travels across the bracket. If it barely moves, the
  // objective is flat and the argmin is dominated by pose noise - the phase has
  // nothing meaningful to lock onto.
  double path_span = 0.0;
  for (int k = 1; k <= kCoarse; ++k) {
    path_span = std::max(path_span, (pts[k] - pts[0]).length());
  }
  result.ill_conditioned = (path_span < stationary_eps);

  double best_s = ss[best_k];
  double best_d2 = dd[best_k];

  double a = ss[std::max(best_k - 1, 0)];
  double b = ss[std::min(best_k + 1, kCoarse)];

  if (b - a > 1e-12) {
    constexpr double kGolden = 0.6180339887498949;
    double c = b - kGolden * (b - a);
    double d = a + kGolden * (b - a);
    double fc = (spline.positionAt(c) - p).length2();
    double fd = (spline.positionAt(d) - p).length2();

    for (int it = 0; it < kRefine; ++it) {
      if (fc < fd) {
        b = d;
        d = c;
        fd = fc;
        c = b - kGolden * (b - a);
        fc = (spline.positionAt(c) - p).length2();
      } else {
        a = c;
        c = d;
        fc = fd;
        d = a + kGolden * (b - a);
        fd = (spline.positionAt(d) - p).length2();
      }
    }

    const double s_star = 0.5 * (a + b);
    const double f_star = (spline.positionAt(s_star) - p).length2();
    if (f_star <= best_d2) {
      best_s = s_star;
      best_d2 = f_star;
    }
  }

  result.s = std::clamp(best_s, s_lo, s_hi);
  result.distance = std::sqrt(best_d2);
  return result;
}

}  // namespace robot_controller
