// Standalone checks for PoseSpline and projectOntoSpline.
//
// NOT wired into CMakeLists yet, deliberately: this package has no test
// infrastructure at all, and the first `colcon test` would also fire
// ament_lint_auto over the pre-existing sources (which have trailing whitespace
// and no copyright headers) and drown this in unrelated failures. Promoting it
// to ament_add_gtest is a follow-up.
//
// Until then it compiles and runs on its own, inside the il_controller
// container, in about two seconds. From the steribot repo root:
//
//   docker exec moveit_servo_il_controller bash -lc
//     'source /opt/ros/humble/setup.bash && bash
//      /ros2_ws/src/robot_controller/test/run_spline_checks.sh'
//
// Note: do NOT pass -I/opt/ros/humble/include/*/ as a glob when compiling this.
// One of those directories shadows a system header and breaks the glibc
// feature-test macros. run_spline_checks.sh lists the include dirs explicitly.
//
// What each check is defending, in rough order of how badly it would hurt:
//
//   1. Uniform-line speed at the ENDS. Guards the one-sided endpoint tangent
//      rule. The duplicate-endpoint alternative reads 50% low at s=0, and every
//      chunk starts at s~0, so that would be a systematic speed dip at chunk
//      rate rather than an obvious failure.
//   4. Constant omega at s=0 and s=maxIndex. Guards dividing the central
//      difference by the actual sample span instead of a fixed 2h, which would
//      halve the angular feedforward at exactly the two most-evaluated points.
//   5. Quaternion sign flips. Neither producer canonicalises the hemisphere;
//      one flipped input without the rebuild-time canonicalisation sends a
//      segment the long way round.
//   7. Phase monotonicity. The forward-only invariant is what stops a
//      doubling-back path from jumping the reference forward into a lunge.
//
// Check 3 skips samples within 1e-3 of a knot: Catmull-Rom is C1 but not C2, so
// a central difference straddling a knot degrades from O(d^2) to O(d) by
// construction. Knot behaviour is covered by the explicit C1 continuity check
// instead.

#include "robot_controller/pose_spline.hpp"
#include <cstdio>
#include <random>
using namespace robot_controller;

static int fails = 0;
static void chk(bool ok, const char* what, double got, double want) {
  if (!ok) { std::printf("  FAIL %-46s got %+.9f want %+.9f\n", what, got, want); ++fails; }
}

int main() {
  // --- 1. collinear uniform: velocityAt == spacing EVERYWHERE incl. ends ----
  {
    const double d = 0.05;
    std::vector<tf2::Vector3> p; std::vector<tf2::Quaternion> q;
    for (int i = 0; i < 10; ++i) { p.emplace_back(d*i, 0, 0); q.emplace_back(0,0,0,1); }
    PoseSpline sp; sp.rebuild(p, q);
    double worst = 0;
    for (double s = 0; s <= 9.0; s += 0.013) worst = std::max(worst, std::fabs(sp.velocityAt(s).x() - d));
    for (double s : {0.0, 0.5, 8.5, 9.0}) worst = std::max(worst, std::fabs(sp.velocityAt(s).x() - d));
    chk(worst < 1e-12, "uniform line: |v - spacing| over whole span", worst, 0.0);
    // and the m/s conversion the node does
    chk(std::fabs(sp.velocityAt(0.0).x()/0.1 - 0.5) < 1e-12, "uniform line: v_ff at s=0 in m/s", sp.velocityAt(0.0).x()/0.1, 0.5);
    chk(std::fabs(sp.velocityAt(9.0).x()/0.1 - 0.5) < 1e-12, "uniform line: v_ff at s=max in m/s", sp.velocityAt(9.0).x()/0.1, 0.5);
  }

  // --- 2. interpolation property: passes THROUGH every waypoint ------------
  {
    std::mt19937 rng(7); std::uniform_real_distribution<double> u(-1,1);
    std::vector<tf2::Vector3> p; std::vector<tf2::Quaternion> q;
    for (int i=0;i<8;++i){ p.emplace_back(u(rng),u(rng),u(rng)); tf2::Quaternion t; t.setRPY(u(rng),u(rng),u(rng)); q.push_back(t); }
    PoseSpline sp; sp.rebuild(p,q);
    double worst=0, worstq=0;
    for (int i=0;i<8;++i){
      worst = std::max(worst, (sp.positionAt(i)-p[i]).length());
      tf2::Quaternion e = sp.orientationAt(i) * q[i].inverse();
      worstq = std::max(worstq, quaternionToAxisAngle(e).length());
    }
    chk(worst < 1e-12, "interpolates every position waypoint", worst, 0.0);
    chk(worstq < 1e-9, "interpolates every orientation waypoint", worstq, 0.0);
  }

  // --- 3. analytic derivative vs central finite difference -----------------
  {
    std::mt19937 rng(11); std::uniform_real_distribution<double> u(-1,1);
    std::vector<tf2::Vector3> p; std::vector<tf2::Quaternion> q;
    for (int i=0;i<7;++i){ p.emplace_back(u(rng),u(rng),u(rng)); q.emplace_back(0,0,0,1); }
    PoseSpline sp; sp.rebuild(p,q);
    const double dlt=1e-5; double worst=0;
    for (double s=0.3; s<=5.7; s+=0.017){
      if (std::fabs(s - std::round(s)) < 1e-3) continue;   // knot: C1 but not C2
      tf2::Vector3 fd = (sp.positionAt(s+dlt)-sp.positionAt(s-dlt))/(2*dlt);
      worst = std::max(worst, (sp.velocityAt(s)-fd).length());
    }
    chk(worst < 1e-8, "analytic velocity vs finite difference (interior)", worst, 0.0);

    // C1 continuity ACROSS the knots, checked directly: the one-sided derivatives
    // must agree. This is what the interior-only FD check above stops covering.
    double jump = 0;
    for (int k = 1; k <= 5; ++k) {
      tf2::Vector3 left  = sp.velocityAt(k - 1e-9);
      tf2::Vector3 right = sp.velocityAt(k + 1e-9);
      jump = std::max(jump, (left - right).length());
    }
    chk(jump < 1e-7, "velocity is continuous across every knot (C1)", jump, 0.0);
  }

  // --- 4. constant angular rate, INCLUDING the endpoints (span vs 2h) ------
  {
    const double rate = 0.2;  // rad per index
    const tf2::Vector3 axis(0,0,1);
    std::vector<tf2::Vector3> p; std::vector<tf2::Quaternion> q;
    for (int i=0;i<10;++i){ p.emplace_back(0,0,0); q.emplace_back(axis, rate*i); }
    PoseSpline sp; sp.rebuild(p,q);
    for (double s : {0.0, 0.5, 4.5, 8.5, 9.0}) {
      double got = sp.angularVelocityAt(s).z();
      chk(std::fabs(got-rate) < 2e-3, "constant omega recovered", got, rate);
    }
    // explicit regression on the endpoint halving bug
    chk(std::fabs(sp.angularVelocityAt(0.0).z()-rate) < 2e-3, "omega at s=0 is NOT halved", sp.angularVelocityAt(0.0).z(), rate);
    chk(std::fabs(sp.angularVelocityAt(9.0).z()-rate) < 2e-3, "omega at s=max is NOT halved", sp.angularVelocityAt(9.0).z(), rate);
  }

  // --- 5. quaternion sign flips must change nothing ------------------------
  {
    const double rate = 0.2; const tf2::Vector3 axis(0,1,0);
    std::vector<tf2::Vector3> p; std::vector<tf2::Quaternion> a, b;
    for (int i=0;i<10;++i){ p.emplace_back(0.01*i,0,0); tf2::Quaternion t(axis, rate*i); a.push_back(t);
      b.push_back(i%2 ? tf2::Quaternion(-t.x(),-t.y(),-t.z(),-t.w()) : t); }
    PoseSpline sa, sb; sa.rebuild(p,a); sb.rebuild(p,b);
    double worst=0;
    for (double s=0; s<=9.0; s+=0.05){
      tf2::Quaternion e = sa.orientationAt(s) * sb.orientationAt(s).inverse();
      worst = std::max(worst, quaternionToAxisAngle(e).length());
      worst = std::max(worst, (sa.angularVelocityAt(s)-sb.angularVelocityAt(s)).length());
    }
    chk(worst < 1e-9, "alternating sign flips are a no-op", worst, 0.0);
  }

  // --- 6. degenerate inputs ------------------------------------------------
  {
    PoseSpline sp;
    chk(sp.rebuild(std::vector<tf2::Vector3>{{1,2,3}}, std::vector<tf2::Quaternion>{{0,0,0,1}}), "N=1 rebuild ok", 1, 1);
    chk(sp.maxIndex()==0.0, "N=1 maxIndex", sp.maxIndex(), 0.0);
    chk((sp.positionAt(-5)-tf2::Vector3(1,2,3)).length()<1e-12, "N=1 clamps s<0", 0, 0);
    chk((sp.positionAt(1e9)-tf2::Vector3(1,2,3)).length()<1e-12, "N=1 clamps s huge", 0, 0);
    chk(sp.velocityAt(0).length()==0.0, "N=1 zero velocity", sp.velocityAt(0).length(), 0.0);
    chk(sp.angularVelocityAt(0).length()==0.0, "N=1 zero omega", sp.angularVelocityAt(0).length(), 0.0);
    chk(std::isfinite(sp.positionAt(std::nan("")).x()), "NaN s does not propagate", 0, 0);

    // N=2 must collapse to an exact lerp
    PoseSpline s2;
    s2.rebuild(std::vector<tf2::Vector3>{{0,0,0},{1,2,3}}, std::vector<tf2::Quaternion>{{0,0,0,1},{0,0,0,1}});
    double w=0; for (double t=0;t<=1.0;t+=0.01) w=std::max(w,(s2.positionAt(t)-tf2::Vector3(t,2*t,3*t)).length());
    chk(w<1e-12, "N=2 is exactly a lerp", w, 0.0);

    // non-finite rejection
    PoseSpline sn;
    bool ok = sn.rebuild(std::vector<tf2::Vector3>{{0,0,0},{std::nan(""),0,0}}, std::vector<tf2::Quaternion>{{0,0,0,1},{0,0,0,1}});
    chk(!ok && sn.empty(), "non-finite input rejected and left empty", ok?1:0, 0);
  }

  // --- 7. projection: recovers a known s, and is monotone ------------------
  {
    std::vector<tf2::Vector3> p; std::vector<tf2::Quaternion> q;
    for (int i=0;i<10;++i){ p.emplace_back(0.05*i, 0.02*std::sin(i), 0); q.emplace_back(0,0,0,1); }
    PoseSpline sp; sp.rebuild(p,q);
    auto r = projectOntoSpline(sp, sp.positionAt(3.7), 0.0, 9.0);
    chk(std::fabs(r.s-3.7) < 1e-3, "projection recovers s=3.7 (full-span acquire)", r.s, 3.7);
    auto rw = projectOntoSpline(sp, sp.positionAt(3.7), 3.2, 4.2);
    chk(std::fabs(rw.s-3.7) < 1e-4, "projection recovers s=3.7 (steady-state window)", rw.s, 3.7);
    chk(!r.ill_conditioned, "moving path not flagged stationary", r.ill_conditioned?1:0, 0);

    // walking the query BACKWARD must never move s backward
    double s=5.0, worst_back=0;
    for (double t=5.0; t>=1.0; t-=0.1){
      auto rr = projectOntoSpline(sp, sp.positionAt(t), s, std::min(s+1.0, 9.0));
      worst_back = std::max(worst_back, s - rr.s);
      s = rr.s;
    }
    chk(worst_back <= 0.0, "phase never decreases on a backward query", worst_back, 0.0);

    // stationary path detection
    std::vector<tf2::Vector3> ps(6, tf2::Vector3(1,1,1));
    std::vector<tf2::Quaternion> qs(6, tf2::Quaternion(0,0,0,1));
    PoseSpline st; st.rebuild(ps,qs);
    auto rs = projectOntoSpline(st, tf2::Vector3(1,1,1), 0.0, 5.0);
    chk(rs.ill_conditioned, "duplicate-waypoint path flagged stationary", rs.ill_conditioned?1:0, 1);
    chk(st.velocityAt(2.5).length()==0.0, "duplicate waypoints give zero feedforward", st.velocityAt(2.5).length(), 0.0);
  }

  std::printf(fails ? "\n%d CHECK(S) FAILED\n" : "\nall checks passed\n", fails);
  return fails ? 1 : 0;
}
