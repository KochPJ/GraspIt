// Pose math for the trajectory view, mirroring policylearning's SteribotROSBagDataset so what is
// drawn here is what the policy trains on:
//   - TCP pose interpolated between recorded samples (linear position, slerp rotation), and
//     treated as missing when the nearest sample is further than tf_max_gap_s away;
//   - obs_horizon observations ending at the playhead, obs_dt_s apart;
//   - pred_horizon future action targets, action_dt_s apart, after the playhead;
//   - "relative" = tcp_pose_to_relative(): the offset from the playhead's TCP position, expressed
//     in the playhead's TCP frame. "absolute" = the robot base frame.
// The backend has already applied the flange -> TCP offset, so positions here are the TCP.

const lerp = (a, b, t) => a + (b - a) * t;

export function lowerBound(times, t) {
  let lo = 0;
  let hi = times.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (times[mid] < t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

export function nearestIndex(times, t) {
  if (!times.length) return -1;
  const right = Math.min(lowerBound(times, t), times.length - 1);
  if (right > 0 && Math.abs(times[right - 1] - t) <= Math.abs(times[right] - t)) return right - 1;
  return right;
}

function slerp(q0, q1, t) {
  const [x0, y0, z0, w0] = q0;
  let [x1, y1, z1, w1] = q1;
  let dot = x0 * x1 + y0 * y1 + z0 * z1 + w0 * w1;
  if (dot < 0) {
    // q and -q are the same rotation; take the short way round.
    [x1, y1, z1, w1] = [-x1, -y1, -z1, -w1];
    dot = -dot;
  }
  if (dot > 0.9995) {
    const q = [lerp(x0, x1, t), lerp(y0, y1, t), lerp(z0, z1, t), lerp(w0, w1, t)];
    const norm = Math.hypot(...q) || 1;
    return q.map((v) => v / norm);
  }
  const theta0 = Math.acos(dot);
  const s0 = Math.sin(theta0 - theta0 * t) / Math.sin(theta0);
  const s1 = Math.sin(theta0 * t) / Math.sin(theta0);
  return [x0 * s0 + x1 * s1, y0 * s0 + y1 * s1, z0 * s0 + z1 * s1, w0 * s0 + w1 * s1];
}

// Rotate vector v by unit quaternion q = [x, y, z, w].
export function rotate(q, v) {
  const [x, y, z, w] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (y * vz - z * vy);
  const ty = 2 * (z * vx - x * vz);
  const tz = 2 * (x * vy - y * vx);
  return [
    vx + w * tx + (y * tz - z * ty),
    vy + w * ty + (z * tx - x * tz),
    vz + w * tz + (x * ty - y * tx),
  ];
}

const conjugate = ([x, y, z, w]) => [-x, -y, -z, w];

export function poseAt(tcp, t, maxGap) {
  const times = tcp?.times_s;
  if (!times?.length || t < times[0] || t > times[times.length - 1]) return null;
  const right = lowerBound(times, t);
  if (times[right] === t) return { p: tcp.position_m[right], q: tcp.quat_xyzw[right] };
  const left = right - 1;
  const t0 = times[left];
  const t1 = times[right];
  if (Math.min(t - t0, t1 - t) > maxGap) return null;
  const a = (t - t0) / (t1 - t0);
  const p0 = tcp.position_m[left];
  const p1 = tcp.position_m[right];
  return {
    p: [lerp(p0[0], p1[0], a), lerp(p0[1], p1[1], a), lerp(p0[2], p1[2], a)],
    q: slerp(tcp.quat_xyzw[left], tcp.quat_xyzw[right], a),
  };
}

// Percent closed as 0..1, or null when no gripper message is close enough in time.
export function gripperAt(gripper, t, maxGap) {
  if (!gripper?.available || !gripper.times_s.length) return null;
  const index = nearestIndex(gripper.times_s, t);
  if (Math.abs(gripper.times_s[index] - t) > maxGap) return null;
  return gripper.closed_01[index];
}

const MAX_CONTEXT_POINTS = 600;

/**
 * Observations and future actions around time `t`, in millimetres, in the chosen frame.
 * Returns null when the bag has no TCP track, and { reference: null } when there is no pose at `t`.
 */
export function trajectoryWindow(motion, t, mode) {
  const tcp = motion?.tcp;
  const cfg = motion?.config;
  if (!tcp?.available || !cfg) return null;
  const reference = poseAt(tcp, t, cfg.tf_max_gap_s);
  if (!reference) return { reference: null };

  const inverse = conjugate(reference.q);
  const toView = (p) => {
    if (mode !== 'relative') return p.map((v) => v * 1000);
    const offset = [p[0] - reference.p[0], p[1] - reference.p[1], p[2] - reference.p[2]];
    return rotate(inverse, offset).map((v) => v * 1000);
  };
  const sample = (time, index, kind) => {
    const pose = poseAt(tcp, time, cfg.tf_max_gap_s);
    if (!pose) return null;
    return {
      kind,
      index,
      dtMs: Math.round((time - t) * 1000),
      xyz: toView(pose.p),
      gripper: gripperAt(motion.gripper, time, cfg.gripper_sync_s),
    };
  };

  const observations = [];
  for (let k = cfg.obs_horizon - 1; k >= 0; k -= 1) {
    const s = sample(t - k * cfg.obs_dt_s, cfg.obs_horizon - 1 - k, 'observation');
    if (s) observations.push(s);
  }
  const actions = [];
  for (let k = 1; k <= cfg.pred_horizon; k += 1) {
    const s = sample(t + k * cfg.action_dt_s, k, 'action');
    if (!s) break;               // the bag ends (or the track has a gap) before the horizon does
    actions.push(s);
  }

  let context = [];
  if (mode !== 'relative') {
    const stride = Math.max(1, Math.ceil(tcp.position_m.length / MAX_CONTEXT_POINTS));
    context = tcp.position_m.filter((_, i) => i % stride === 0).map(toView);
  }

  return {
    reference: toView(reference.p),
    observations,
    actions,
    predHorizon: cfg.pred_horizon,
    actionDtMs: Math.round(cfg.action_dt_s * 1000),
    context,
  };
}
