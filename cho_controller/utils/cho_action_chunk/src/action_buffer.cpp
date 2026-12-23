// Copyright 2026 Hyunho Cho
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "cho_action_chunk/action_buffer.hpp"

#include <algorithm>
#include <cmath>

#include <pinocchio/spatial/explog.hpp>

namespace cho_action_chunk
{
bool parse_interpolation(const std::string & text, Interpolation & out)
{
  if (text == "linear") {
    out = Interpolation::kLinear;
    return true;
  }
  if (text == "pchip") {
    out = Interpolation::kPchip;
    return true;
  }
  if (text == "spline") {
    out = Interpolation::kSpline;
    return true;
  }
  if (text == "polyfit") {
    out = Interpolation::kPolyFit;
    return true;
  }
  return false;
}

namespace
{
// Minimum-jerk weight, 10s^3 - 15s^4 + 6s^5 -- the quintic deoxys' min-jerk
// interpolators use. Its first and second derivatives vanish at both ends, so
// the weight itself introduces neither a velocity nor an acceleration step at
// either boundary (what a splice inside a running window keeps is in
// ActionBuffer::Params::blend_duration). The cubic smoothstep this replaced was
// flat in velocity only.
double min_jerk(const double ratio)
{
  const double s = std::clamp(ratio, 0.0, 1.0);
  return s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
}

// d(min_jerk)/ds = 30 s^2 (1 - s)^2, zero outside the window.
double min_jerk_rate(const double ratio)
{
  if (ratio <= 0.0 || ratio >= 1.0) {
    return 0.0;
  }
  const double rest = 1.0 - ratio;
  return 30.0 * ratio * ratio * rest * rest;
}

Waypoint blend_waypoints(const Waypoint & old_wp, const Waypoint & new_wp, const double weight)
{
  Waypoint out = new_wp;
  const double kept = 1.0 - weight;
  out.joints = weight * new_wp.joints + kept * old_wp.joints;
  out.pose = SE3::Interpolate(old_wp.pose, new_wp.pose, weight);
  if (new_wp.has_joint_velocity && old_wp.has_joint_velocity) {
    out.joint_velocity = weight * new_wp.joint_velocity + kept * old_wp.joint_velocity;
  }
  if (new_wp.has_gripper && old_wp.has_gripper &&
    new_wp.gripper_mode == old_wp.gripper_mode)
  {
    out.gripper = weight * new_wp.gripper + kept * old_wp.gripper;
  }
  return out;
}
// Whether knot k has a neighbour on that side to take a slope from. A
// zero-length interval carries no slope, so it counts as no neighbour.
bool has_previous(const std::vector<Waypoint> & series, const std::size_t k)
{
  return k > 0 && series[k].t > series[k - 1].t;
}

bool has_next(const std::vector<Waypoint> & series, const std::size_t k)
{
  return k + 1 < series.size() && series[k + 1].t > series[k].t;
}

// PCHIP tangent at knot k, per axis: the weighted harmonic mean of the two
// adjacent slopes (Fritsch-Butland, the interior rule of scipy's
// PchipInterpolator), and zero where they disagree in sign. That keeps every
// segment monotone between its waypoints, so the curve never leaves the range
// its neighbours span. An end knot takes its one adjacent slope.
template<typename Vector, typename Get>
Vector pchip_tangent(const std::vector<Waypoint> & series, const std::size_t k, const Get & get)
{
  const bool previous = has_previous(series, k);
  const bool next = has_next(series, k);
  if (!previous && !next) {return Vector::Zero();}
  if (!previous) {
    return (get(series[k + 1]) - get(series[k])) / (series[k + 1].t - series[k].t);
  }
  if (!next) {
    return (get(series[k]) - get(series[k - 1])) / (series[k].t - series[k - 1].t);
  }
  const double h0 = series[k].t - series[k - 1].t;
  const double h1 = series[k + 1].t - series[k].t;
  const Vector d0 = (get(series[k]) - get(series[k - 1])) / h0;
  const Vector d1 = (get(series[k + 1]) - get(series[k])) / h1;
  const double w0 = 2.0 * h1 + h0;
  const double w1 = h1 + 2.0 * h0;
  Vector tangent;
  for (Eigen::Index axis = 0; axis < tangent.size(); ++axis) {
    tangent(axis) = (d0(axis) * d1(axis) > 0.0)
      ? (w0 + w1) / (w0 / d0(axis) + w1 / d1(axis))
      : 0.0;
  }
  return tangent;
}

// World-aligned angular rate over the segment from waypoint a to waypoint b.
Eigen::Vector3d segment_rate(const Waypoint & a, const Waypoint & b)
{
  const Eigen::Matrix3d turn = b.pose.rotation() * a.pose.rotation().transpose();
  return pinocchio::log3(turn) / (b.t - a.t);
}

// World-aligned angular-rate tangent at knot k: the rotation counterpart of
// pchip_tangent. Zero where the two adjacent rates turn back on each other;
// otherwise the time-weighted direction of the two, at the weighted harmonic
// mean of their magnitudes. A plain average would let one fast segment next
// door whip this one backwards before it turns forward, which is the overshoot
// the harmonic mean exists to stop.
Eigen::Vector3d rotation_tangent(const std::vector<Waypoint> & series, const std::size_t k)
{
  const bool previous = has_previous(series, k);
  const bool next = has_next(series, k);
  if (!previous && !next) {return Eigen::Vector3d::Zero();}
  if (!previous) {return segment_rate(series[k], series[k + 1]);}
  if (!next) {return segment_rate(series[k - 1], series[k]);}
  const double h0 = series[k].t - series[k - 1].t;
  const double h1 = series[k + 1].t - series[k].t;
  const Eigen::Vector3d r0 = segment_rate(series[k - 1], series[k]);
  const Eigen::Vector3d r1 = segment_rate(series[k], series[k + 1]);
  // A positive dot product also guarantees both rates and the weighted sum
  // below are nonzero.
  if (!(r0.dot(r1) > 0.0)) {return Eigen::Vector3d::Zero();}
  const Eigen::Vector3d direction = h1 * r0 + h0 * r1;
  const double w0 = 2.0 * h1 + h0;
  const double w1 = h1 + 2.0 * h0;
  const double magnitude = (w0 + w1) / (w0 / r0.norm() + w1 / r1.norm());
  return direction * (magnitude / direction.norm());
}

// Slopes of the not-a-knot cubic spline through (t_i, values.row(i)), for every
// column at once, built as scipy's CubicSpline builds them: interior rows from
// continuity of the second derivative, the two end rows from continuity of the
// third derivative across the second and the second-to-last knots. Needs four
// or more strictly increasing knots. Allocates: splice time only.
Eigen::MatrixXd spline_slopes(const std::vector<double> & t, const Eigen::MatrixXd & values)
{
  const auto n = static_cast<Eigen::Index>(t.size());
  std::vector<double> h(t.size() - 1);
  for (std::size_t i = 0; i + 1 < t.size(); ++i) {h[i] = t[i + 1] - t[i];}
  const auto width = [&h](const Eigen::Index i) {return h[static_cast<std::size_t>(i)];};
  const auto chord = [&values, &width](const Eigen::Index i) {
      return Eigen::RowVectorXd((values.row(i + 1) - values.row(i)) / width(i));
    };

  Eigen::MatrixXd system = Eigen::MatrixXd::Zero(n, n);
  Eigen::MatrixXd rhs(n, values.cols());
  for (Eigen::Index i = 1; i + 1 < n; ++i) {
    system(i, i - 1) = width(i);
    system(i, i) = 2.0 * (width(i - 1) + width(i));
    system(i, i + 1) = width(i - 1);
    rhs.row(i) = 3.0 * (width(i) * chord(i - 1) + width(i - 1) * chord(i));
  }
  const double head = width(0) + width(1);
  system(0, 0) = width(1);
  system(0, 1) = head;
  rhs.row(0) = ((width(0) + 2.0 * head) * width(1) * chord(0) +
    width(0) * width(0) * chord(1)) / head;
  const double tail = width(n - 2) + width(n - 3);
  system(n - 1, n - 1) = width(n - 3);
  system(n - 1, n - 2) = tail;
  rhs.row(n - 1) = (width(n - 2) * width(n - 2) * chord(n - 3) +
    (2.0 * tail + width(n - 2)) * width(n - 3) * chord(n - 2)) / tail;
  return system.partialPivLu().solve(rhs);
}

// Write the slopes the sampler draws `chunk` with. Only the chunk's own
// waypoints are used, so a later chunk can never reshape this one's curve.
void assign_tangents(std::vector<Waypoint> & chunk, const Interpolation interpolation)
{
  if (interpolation == Interpolation::kLinear || chunk.empty()) {return;}
  bool increasing = true;
  for (std::size_t i = 0; i + 1 < chunk.size(); ++i) {
    increasing = increasing && chunk[i + 1].t > chunk[i].t;
  }

  if (interpolation == Interpolation::kSpline && chunk.size() >= 4 && increasing) {
    // Rotation as rotation vectors about the chunk's first waypoint: a chunk
    // turns far less than pi from where it starts.
    const Eigen::Matrix3d origin = chunk.front().pose.rotation();
    std::vector<double> t(chunk.size());
    Eigen::MatrixXd values(static_cast<Eigen::Index>(chunk.size()), 13);
    for (std::size_t i = 0; i < chunk.size(); ++i) {
      const auto row = static_cast<Eigen::Index>(i);
      t[i] = chunk[i].t;
      values.row(row).head<7>() = chunk[i].joints.transpose();
      values.row(row).segment<3>(7) = chunk[i].pose.translation().transpose();
      values.row(row).tail<3>() = pinocchio::log3(
        Eigen::Matrix3d(origin.transpose() * chunk[i].pose.rotation())).transpose();
    }
    const Eigen::MatrixXd slopes = spline_slopes(t, values);
    if (slopes.allFinite()) {
      for (std::size_t i = 0; i < chunk.size(); ++i) {
        const auto row = static_cast<Eigen::Index>(i);
        chunk[i].joint_tangent = slopes.row(row).head<7>().transpose();
        chunk[i].linear_tangent = slopes.row(row).segment<3>(7).transpose();
        // d/dt [origin exp(r)] has body rate Jr(r) r_dot; world-aligned by R.
        Eigen::Matrix3d exp_jacobian;
        pinocchio::Jexp3(Eigen::Vector3d(values.row(row).tail<3>().transpose()), exp_jacobian);
        chunk[i].angular_tangent = chunk[i].pose.rotation() *
          (exp_jacobian * slopes.row(row).tail<3>().transpose());
      }
      return;
    }
  }

  // PCHIP, and the fallback for a chunk too short for not-a-knot ends.
  const auto joints_of = [](const Waypoint & waypoint) -> const Vector7 & {
      return waypoint.joints;
    };
  const auto translation_of = [](const Waypoint & waypoint) -> Eigen::Vector3d {
      return waypoint.pose.translation();
    };
  for (std::size_t k = 0; k < chunk.size(); ++k) {
    chunk[k].joint_tangent = pchip_tangent<Vector7>(chunk, k, joints_of);
    chunk[k].linear_tangent = pchip_tangent<Eigen::Vector3d>(chunk, k, translation_of);
    chunk[k].angular_tangent = rotation_tangent(chunk, k);
  }
}

// Replace `chunk`'s positions with the least-squares polynomial of `degree` in
// time through them, per axis, and its slopes with that polynomial's
// derivative: VLA-RAIL's intra-chunk fit. Joints and translation are fitted as
// they are; rotation as rotation vectors about the chunk's first waypoint, as
// the spline does. The gripper is left alone (it is edge-detected downstream).
// False, with `chunk` untouched, when there are no more waypoints than
// coefficients (nothing to average: the caller interpolates instead), when the
// times are not strictly increasing, or when the fit is not finite. Allocates:
// splice time only.
bool fit_polynomial(std::vector<Waypoint> & chunk, const int degree)
{
  const auto count = static_cast<Eigen::Index>(chunk.size());
  const Eigen::Index terms = degree + 1;
  if (degree < 1 || count <= terms) {return false;}
  for (std::size_t i = 0; i + 1 < chunk.size(); ++i) {
    if (!(chunk[i + 1].t > chunk[i].t)) {return false;}
  }

  // Time scaled to [0, 1] over the chunk: a Vandermonde matrix in ROS-time
  // seconds would be singular in double precision.
  const double start = chunk.front().t;
  const double span = chunk.back().t - start;
  Eigen::MatrixXd basis(count, terms);
  Eigen::MatrixXd rate_basis = Eigen::MatrixXd::Zero(count, terms);
  for (Eigen::Index i = 0; i < count; ++i) {
    const double s = (chunk[static_cast<std::size_t>(i)].t - start) / span;
    double power = 1.0;
    for (Eigen::Index j = 0; j < terms; ++j) {
      basis(i, j) = power;
      if (j + 1 < terms) {rate_basis(i, j + 1) = static_cast<double>(j + 1) * power / span;}
      power *= s;
    }
  }

  const Eigen::Matrix3d origin = chunk.front().pose.rotation();
  Eigen::MatrixXd values(count, 13);
  for (Eigen::Index i = 0; i < count; ++i) {
    const Waypoint & waypoint = chunk[static_cast<std::size_t>(i)];
    values.row(i).head<7>() = waypoint.joints.transpose();
    values.row(i).segment<3>(7) = waypoint.pose.translation().transpose();
    values.row(i).tail<3>() = pinocchio::log3(
      Eigen::Matrix3d(origin.transpose() * waypoint.pose.rotation())).transpose();
  }
  const Eigen::MatrixXd coefficients = basis.colPivHouseholderQr().solve(values);
  const Eigen::MatrixXd fitted = basis * coefficients;
  const Eigen::MatrixXd rates = rate_basis * coefficients;
  if (!fitted.allFinite() || !rates.allFinite()) {return false;}

  for (Eigen::Index i = 0; i < count; ++i) {
    Waypoint & waypoint = chunk[static_cast<std::size_t>(i)];
    const Eigen::Vector3d rotation_vector = fitted.row(i).tail<3>().transpose();
    const Eigen::Matrix3d rotation = origin * pinocchio::exp3(rotation_vector);
    waypoint.joints = fitted.row(i).head<7>().transpose();
    waypoint.pose = SE3(rotation, Eigen::Vector3d(fitted.row(i).segment<3>(7).transpose()));
    waypoint.joint_tangent = rates.row(i).head<7>().transpose();
    waypoint.linear_tangent = rates.row(i).segment<3>(7).transpose();
    // d/dt [origin exp(r)] has body rate Jr(r) r_dot; world-aligned by R.
    Eigen::Matrix3d exp_jacobian;
    pinocchio::Jexp3(rotation_vector, exp_jacobian);
    waypoint.angular_tangent = rotation * (exp_jacobian * rates.row(i).tail<3>().transpose());
  }
  return true;
}

// The rate `series` reaches its last waypoint with: the end of its last
// segment, as the sampler draws it. False when it has no segment to take a rate
// from. Defined below, beside the samplers it uses.
bool end_rate(
  const std::vector<Waypoint> & series, Interpolation interpolation, Vector7 & joint_rate,
  Vector6 & twist);

// Whether, and at what rate, the blend's outgoing trajectory carries on past
// its last waypoint for a splice at `now`. `outgoing` is that trajectory before
// any pruning, so the last segment is still there when `now` is on (or a
// rounding error past) its last waypoint.
//
// Only under kPolyFit, whose end rate is the fitted polynomial's. An
// interpolating curve through a sampled policy's waypoints ends at its least
// reliable rate -- a not-a-knot spline's end slope extrapolates the last
// waypoints' noise -- and carrying that on for the window drove the reference
// off the path: on GR00T chunks at full sampling noise (spline, 0.25 s blend)
// the error to the next chunk's first waypoints rose from 15 to 29-35 mm.
void set_carry_on(Timeline & timeline, const std::vector<Waypoint> & outgoing, const double now)
{
  timeline.previous_carries_on =
    timeline.interpolation == Interpolation::kPolyFit && !outgoing.empty() &&
    now <= outgoing.back().t + ActionBuffer::kCarryOnTolerance &&
    end_rate(
    outgoing, timeline.interpolation, timeline.previous_joint_rate, timeline.previous_twist);
}

// First waypoint of `series` (ascending in t) that is not before `now`.
std::vector<Waypoint>::const_iterator first_due(
  const std::vector<Waypoint> & series, const double now)
{
  return std::lower_bound(
    series.begin(), series.end(), now,
    [](const Waypoint & waypoint, const double time) {return waypoint.t < time;});
}

// Drop the waypoints the reference has already played: everything before
// `now` - kSampleLag except the last such one, which is the origin of the
// segment that instant lies in. Nothing at or after it reads an older waypoint
// -- a segment is drawn from its two end waypoints and the slopes stored on
// them -- so sample(t) for any t >= now - kSampleLag is exactly what it was.
// `now` is the arrival on the node's clock, and the control cycle samples on a
// clock that runs behind it (ChunkSessionClock): cut at `now` itself, a cycle
// behind the kept waypoint sampled the hold in front of it, at rate zero. Without this the timeline grew by a chunk's
// worth on every splice and was copied whole each time: ~36k waypoints after
// ten minutes at 15 Hz.
void drop_played(std::vector<Waypoint> & series, const double now)
{
  const auto due = first_due(series, now - ActionBuffer::kSampleLag);
  if (due - series.cbegin() > 1) {
    series.erase(series.cbegin(), due - 1);
  }
}

// A knot carrying what `timeline` EMITS at `t` -- the blend, where one runs --
// with the emitted velocity as its slopes, so the cubic samplers leave the knot
// at exactly that position and velocity. Velocity is the curve's slope here, not
// a supplied rate (has_joint_velocity stays false).
Waypoint emitted_knot(const Timeline & timeline, const double t)
{
  Reference emitted;
  sample_timeline(timeline, t, emitted);
  Waypoint knot;
  knot.t = t;
  knot.joints = emitted.joints;
  knot.pose = emitted.pose;
  knot.joint_velocity = emitted.joint_velocity;
  knot.gripper = emitted.gripper;
  knot.has_gripper = emitted.has_gripper;
  knot.gripper_mode = emitted.gripper_mode;
  knot.joint_tangent = emitted.joint_velocity;
  knot.linear_tangent = emitted.twist.head<3>();
  knot.angular_tangent = emitted.twist.tail<3>();
  return knot;
}

// The outgoing trajectory for a splice at `now` that lands inside a blend still
// running from an earlier splice. It has to be what the timeline was EMITTING,
// not its waypoints: handing over the waypoints restarted the blend from the
// pre-blend trajectory, a reference step of (1 - w(T/tau)) of the gap -- 21% at
// tau = 0.1 s and 79% at tau = 0.2 s for 15 Hz chunks.
//
// The emitted curve is re-expressed as knots: one at `now`, one at each
// remaining waypoint inside the running window, each carrying the emitted
// position and velocity, plus the segment origin before `now`. Waypoints at or
// past the window's end are copied as they are, since there the emission IS the
// waypoint curve; if the waypoints end inside the window, a knot at its end
// carries the settled value. Between knots inside the window the cubic is an
// approximation of the blend it stands in for -- exact in position and velocity
// at every knot, not in acceleration.
std::vector<Waypoint> emitted_outgoing(
  const Timeline & timeline, const double now, const double fallback_span)
{
  const std::vector<Waypoint> & series = timeline.waypoints;
  const auto due = first_due(series, now);

  // Segment origin, so a control cycle on a clock behind `now` (by up to
  // kSampleLag) still samples a moving curve rather than the hold in front of
  // its first knot: the last waypoint before that instant or the oldest kept,
  // else the running blend's start, else one blend duration back.
  double origin = now - fallback_span;
  auto played = due;
  if (due != series.cbegin()) {
    played = first_due(series, now - ActionBuffer::kSampleLag);
    if (played != series.cbegin()) {--played;}
    origin = played->t;
    ++played;
  } else if (timeline.blend_start < now) {
    origin = timeline.blend_start;
  }

  std::vector<Waypoint> outgoing;
  outgoing.reserve(static_cast<std::size_t>(series.cend() - played) + 3);
  outgoing.push_back(emitted_knot(timeline, origin));
  for (; played < due; ++played) {outgoing.push_back(emitted_knot(timeline, played->t));}
  outgoing.push_back(emitted_knot(timeline, now));
  for (auto waypoint = due; waypoint != series.cend(); ++waypoint) {
    if (!(waypoint->t > now)) {continue;}
    outgoing.push_back(
      waypoint->t < timeline.blend_end ? emitted_knot(timeline, waypoint->t) : *waypoint);
  }
  if (outgoing.back().t < timeline.blend_end) {
    outgoing.push_back(emitted_knot(timeline, timeline.blend_end));
  }
  return outgoing;
}
}  // namespace

void ActionBuffer::reset()
{
  timeline_ = Timeline{};
  timeline_.interpolation = params_.interpolation;
  space_set_ = false;
}

double ActionBuffer::horizon_end() const
{
  return timeline_.waypoints.empty() ? 0.0 : timeline_.waypoints.back().t;
}

double ActionBuffer::remaining_horizon(const double now) const
{
  return timeline_.waypoints.empty()
    ? 0.0
    : std::max(0.0, timeline_.waypoints.back().t - now);
}

ActionBuffer::SpliceResult ActionBuffer::splice(
  const std::vector<Waypoint> & incoming, const ActionSpace space, const double now,
  const double control_dt)
{
  SpliceResult result;
  if (incoming.empty()) {return result;}

  // Drop the prefix the robot already executed while inference ran. The LAST
  // dropped waypoint is retained as the segment origin so `now` falls inside a
  // segment and interpolation stays continuous -- without it the first sample
  // after a splice would jump straight to the first future waypoint.
  //
  // Strictly `<`, not `<=`: a waypoint due exactly now is not in the past, it is
  // due. With `<=` the arrival-time path dropped waypoint 0 of EVERY chunk,
  // because there t_obs is the arrival instant, so dropped_past counted one per
  // chunk by construction and was useless as the inference-latency alarm it
  // exists to be. Measured in MuJoCo: 15 accepted chunks reported exactly 15
  // dropped waypoints.
  std::size_t first_future = 0;
  while (first_future < incoming.size() && incoming[first_future].t < now) {++first_future;}
  result.dropped_past = first_future;
  result.admitted = incoming.size() - first_future;

  // Nothing in the chunk is still ahead: it leaves the timeline exactly as it
  // was, action space and blend included. Spliced, its last waypoint would
  // become the segment origin and replace every buffered waypoint from there on:
  // one late chunk would erase a good horizon and leave the arm on a stale
  // waypoint.
  if (result.admitted == 0) {return result;}

  // A chunk that switches action space invalidates the whole timeline: joint and
  // task waypoints are not interpolatable against each other, and a blend across
  // the switch would mean interpolating a pose toward a joint vector's stand-in
  // pose. The historical code reset only the interpolation seed on this switch
  // and left the rate-limiter state, so the first post-switch cycle ramped from a
  // value latched at goal start. Clearing the timeline here does not change
  // that: the host re-seeds the limiter, with
  // ReferenceLimiter::seed_with_rates(), on the first control cycle that
  // samples the new space.
  if (space_set_ && space != timeline_.space) {
    timeline_.waypoints.clear();
    timeline_.previous.clear();
    timeline_.blend_end = 0.0;
    timeline_.previous_carries_on = false;
    result.space_reset = true;
  }
  timeline_.space = space;
  space_set_ = true;

  const std::size_t origin = (first_future > 0) ? first_future - 1 : 0;
  std::vector<Waypoint> admitted(incoming.begin() + static_cast<std::ptrdiff_t>(origin),
    incoming.end());

  // Aggregate values where an incoming waypoint lands on a buffered slot.
  if (params_.aggregate_weight < 1.0 && !timeline_.waypoints.empty()) {
    const double tolerance = std::max(0.0, params_.slot_tolerance) * control_dt;
    for (Waypoint & candidate : admitted) {
      const auto match = std::min_element(
        timeline_.waypoints.begin(), timeline_.waypoints.end(),
        [&candidate](const Waypoint & lhs, const Waypoint & rhs) {
          return std::abs(lhs.t - candidate.t) < std::abs(rhs.t - candidate.t);
        });
      if (match != timeline_.waypoints.end() && std::abs(match->t - candidate.t) <= tolerance) {
        candidate = blend_waypoints(*match, candidate, params_.aggregate_weight);
      }
    }
  }

  // polyfit fits what the chunk has left to play, from the retained segment
  // origin on (VLA-RAIL fits the chunk after dropping the steps inference
  // latency overran); a chunk too short to fit is interpolated by the spline.
  if (params_.interpolation != Interpolation::kPolyFit ||
    !fit_polynomial(admitted, params_.poly_degree))
  {
    assign_tangents(
      admitted, params_.interpolation == Interpolation::kPolyFit ?
      Interpolation::kSpline : params_.interpolation);
  }

  // Everything the new chunk covers is replaced by it; the old tail beyond that
  // is discarded (LeRobot's ActionQueue does the same on an RTC merge). Buffered
  // waypoints strictly BEFORE the new chunk's start are kept, so a chunk that
  // begins in the future does not leave a gap.
  const double new_start = admitted.front().t;
  std::vector<Waypoint> merged;
  merged.reserve(timeline_.waypoints.size() + admitted.size());
  for (const Waypoint & existing : timeline_.waypoints) {
    if (existing.t < new_start) {merged.push_back(existing);}
  }

  if (params_.blend_duration > 0.0 && !timeline_.waypoints.empty() && !result.space_reset) {
    // Built from the timeline as it stands, before any of it is replaced.
    if (now < timeline_.blend_end && !timeline_.previous.empty()) {
      timeline_.previous = emitted_outgoing(timeline_, now, params_.blend_duration);
      set_carry_on(timeline_, timeline_.previous, now);
    } else {
      timeline_.previous = timeline_.waypoints;
      set_carry_on(timeline_, timeline_.waypoints, now);
      drop_played(timeline_.previous, now);
    }
    timeline_.blend_start = now;
    timeline_.blend_end = now + params_.blend_duration;
  }

  merged.insert(merged.end(), admitted.begin(), admitted.end());
  drop_played(merged, now);
  timeline_.waypoints = std::move(merged);
  return result;
}

namespace
{
// Cubic Hermite basis at ratio s in [0, 1], and its derivatives in s.
struct HermiteBasis
{
  double h00, h10, h01, h11;
  double d00, d10, d01, d11;
};

HermiteBasis hermite_basis(const double s)
{
  const double s2 = s * s;
  const double s3 = s2 * s;
  return {
    2.0 * s3 - 3.0 * s2 + 1.0, s3 - 2.0 * s2 + s, -2.0 * s3 + 3.0 * s2, s3 - s2,
    6.0 * s2 - 6.0 * s, 3.0 * s2 - 4.0 * s + 1.0, -6.0 * s2 + 6.0 * s, 3.0 * s2 - 2.0 * s};
}

// Straight segment from `start` to `end`: the historical sampler, unchanged.
void sample_linear(
  const Waypoint & start, const Waypoint & end, const double now, Reference & out)
{
  const double span = end.t - start.t;
  const double ratio = (span > 0.0) ? (now - start.t) / span : 0.0;
  const double inverse_span = (span > 0.0) ? 1.0 / span : 0.0;

  out.joints = start.joints + ratio * (end.joints - start.joints);
  // Screw interpolation (exp6 of a fraction of log6 of the relative transform),
  // so a segment that both translates and rotates follows a constant screw axis
  // rather than a component-wise lerp. Same call the historical Franka pipeline
  // used, kept for that continuity. The consequence worth knowing: within such a
  // segment the position path curves slightly off the straight line that the
  // finite-differenced twist below describes. At the 30-50 Hz waypoint spacing
  // these chunks carry, that difference is far below the reference limiter's
  // resolution; it would matter for sparse waypoints seconds apart.
  out.pose = SE3::Interpolate(start.pose, end.pose, ratio);
  out.joint_velocity = (end.joints - start.joints) * inverse_span;

  // World-aligned twist: linear from the translation difference, angular from the
  // world-frame rotation difference. MIT's joint_velocity_reference() consumes a
  // LOCAL_WORLD_ALIGNED Jacobian, so the angular part must be world-aligned too.
  out.twist.head<3>() = (end.pose.translation() - start.pose.translation()) * inverse_span;
  out.twist.tail<3>() =
    pinocchio::log3(end.pose.rotation() * start.pose.rotation().transpose()) * inverse_span;
}

// Cubic Hermite segment from series[i] to series[i + 1]; span must be positive.
//
// Translation and rotation are interpolated separately rather than along a
// screw, so the position path is the curve the reported twist describes.
// Rotation is a cubic in the tangent space at the segment's start:
//
//   R(s) = R_a exp(h(s)),  h(0) = 0,  h(1) = log(R_a^T R_b)
//
// with the end tangent mapped through the inverse right Jacobian of exp, so the
// world angular rate at the end of this segment equals the one the next segment
// starts with exactly, not just to first order in the segment's angle.
void sample_cubic(
  const std::vector<Waypoint> & series, const std::size_t i, const double now, Reference & out)
{
  const Waypoint & start = series[i];
  const Waypoint & end = series[i + 1];
  const double span = end.t - start.t;
  const HermiteBasis basis = hermite_basis((now - start.t) / span);

  const Vector7 joint_out = span * start.joint_tangent;
  const Vector7 joint_in = span * end.joint_tangent;
  out.joints = basis.h00 * start.joints + basis.h10 * joint_out +
    basis.h01 * end.joints + basis.h11 * joint_in;
  out.joint_velocity = (basis.d00 * start.joints + basis.d10 * joint_out +
    basis.d01 * end.joints + basis.d11 * joint_in) / span;

  const Eigen::Vector3d & p0 = start.pose.translation();
  const Eigen::Vector3d & p1 = end.pose.translation();
  const Eigen::Vector3d linear_out = span * start.linear_tangent;
  const Eigen::Vector3d linear_in = span * end.linear_tangent;
  const Eigen::Vector3d translation =
    basis.h00 * p0 + basis.h10 * linear_out + basis.h01 * p1 + basis.h11 * linear_in;
  out.twist.head<3>() =
    (basis.d00 * p0 + basis.d10 * linear_out + basis.d01 * p1 + basis.d11 * linear_in) / span;

  const Eigen::Matrix3d & r0 = start.pose.rotation();
  const Eigen::Matrix3d relative = r0.transpose() * end.pose.rotation();
  const Eigen::Vector3d angle = pinocchio::log3(relative);
  // Jr(angle)^-1: turns the end knot's body rate into the rate of h at s = 1.
  Eigen::Matrix3d inverse_jacobian;
  pinocchio::Jlog3(relative, inverse_jacobian);
  const Eigen::Vector3d spin_out = span * (r0.transpose() * start.angular_tangent);
  const Eigen::Vector3d spin_in = span *
    (inverse_jacobian * (end.pose.rotation().transpose() * end.angular_tangent));
  const Eigen::Vector3d local = basis.h10 * spin_out + basis.h01 * angle + basis.h11 * spin_in;
  const Eigen::Vector3d local_rate =
    (basis.d10 * spin_out + basis.d01 * angle + basis.d11 * spin_in) / span;
  const Eigen::Matrix3d rotation = r0 * pinocchio::exp3(local);
  // d/dt [R_a exp(h)] = R exp-rate: body rate Jr(h) h_dot, world-aligned by R.
  Eigen::Matrix3d exp_jacobian;
  pinocchio::Jexp3(local, exp_jacobian);
  out.twist.tail<3>() = rotation * (exp_jacobian * local_rate);
  out.pose = SE3(rotation, translation);
}

bool sample_series(
  const std::vector<Waypoint> & series, const ActionSpace space,
  const Interpolation interpolation, const double now, Reference & out)
{
  if (series.empty()) {return false;}

  out = Reference{};
  out.space = space;
  out.valid = true;

  const Waypoint & front = series.front();
  const Waypoint & back = series.back();

  if (now <= front.t) {
    out.joints = front.joints;
    out.pose = front.pose;
    out.gripper = front.gripper;
    out.has_gripper = front.has_gripper;
    out.gripper_mode = front.gripper_mode;
    if (front.has_joint_velocity) {out.joint_velocity = front.joint_velocity;}
    return true;
  }
  if (now >= back.t) {
    out.joints = back.joints;
    out.pose = back.pose;
    out.gripper = back.gripper;
    out.has_gripper = back.has_gripper;
    out.gripper_mode = back.gripper_mode;
    // Velocity deliberately left at zero: the horizon is exhausted.
    return true;
  }

  // Segment containing `now`. upper_bound gives the first waypoint strictly after
  // it, which is the segment end; `now` is inside the horizon here, so the result
  // is neither begin() nor end().
  const auto upper = std::upper_bound(
    series.begin(), series.end(), now,
    [](const double time, const Waypoint & wp) {return time < wp.t;});
  const std::size_t index = static_cast<std::size_t>((upper - 1) - series.begin());
  const Waypoint & start = series[index];
  const Waypoint & end = series[index + 1];

  const double span = end.t - start.t;
  const double ratio = (span > 0.0) ? (now - start.t) / span : 0.0;

  if (interpolation != Interpolation::kLinear && span > 0.0) {
    sample_cubic(series, index, now, out);
  } else {
    sample_linear(start, end, now, out);
  }

  // A rate the chunk supplied outranks the one the curve implies, whichever
  // interpolation drew the curve.
  if (start.has_joint_velocity && end.has_joint_velocity) {
    out.joint_velocity = start.joint_velocity + ratio * (end.joint_velocity - start.joint_velocity);
  }

  // The gripper stays linear: it is edge-detected and deadbanded downstream, and
  // a cubic would only move its crossing by a fraction of a segment.
  if (start.has_gripper && end.has_gripper) {
    out.gripper = start.gripper + ratio * (end.gripper - start.gripper);
    out.has_gripper = true;
    out.gripper_mode = end.gripper_mode;
  } else if (start.has_gripper) {
    out.gripper = start.gripper;
    out.has_gripper = true;
    out.gripper_mode = start.gripper_mode;
  }

  return true;
}

// The blend of two trajectories, weighted `ratio` toward `to`, with the rate
// that weight changes at. The reported velocities are the derivative of the
// reported positions: the weighted rates plus ratio_rate * (to - from). Without
// that term the feed-forward lagged the reference through every blend.
// Translation blends linearly and rotation along the geodesic from `from`,
// R = R_from exp(w phi), phi = log(R_from^T R_to), so the angular rate has a
// closed form (the screw SE3::Interpolate couples the two and has none).
Reference mix(const Reference & from, const Reference & to, const double ratio, const double ratio_rate)
{
  Reference out = to;
  const double kept = 1.0 - ratio;
  out.joints = ratio * to.joints + kept * from.joints;
  out.joint_velocity =
    ratio * to.joint_velocity + kept * from.joint_velocity + ratio_rate * (to.joints - from.joints);

  const Eigen::Vector3d translation =
    ratio * to.pose.translation() + kept * from.pose.translation();
  const Eigen::Matrix3d relative = from.pose.rotation().transpose() * to.pose.rotation();
  const Eigen::Vector3d phi = pinocchio::log3(relative);
  const Eigen::Vector3d u = ratio * phi;
  const Eigen::Matrix3d rotation = from.pose.rotation() * pinocchio::exp3(u);
  out.pose = SE3(rotation, translation);

  out.twist.head<3>() = ratio * to.twist.head<3>() + kept * from.twist.head<3>() +
    ratio_rate * (to.pose.translation() - from.pose.translation());
  // d/dt R_from exp(u) = omega_from + R Jr(u) du/dt, with
  // du/dt = ratio_rate phi + ratio Jlog(relative) R_to^T (omega_to - omega_from).
  Eigen::Matrix3d log_jacobian;
  pinocchio::Jlog3(relative, log_jacobian);
  Eigen::Matrix3d exp_jacobian;
  pinocchio::Jexp3(u, exp_jacobian);
  const Eigen::Vector3d phi_rate = log_jacobian *
    (to.pose.rotation().transpose() * (to.twist.tail<3>() - from.twist.tail<3>()));
  out.twist.tail<3>() = from.twist.tail<3>() +
    rotation * exp_jacobian * (ratio_rate * phi + ratio * phi_rate);

  if (from.has_gripper && to.has_gripper && from.gripper_mode == to.gripper_mode) {
    out.gripper = ratio * to.gripper + kept * from.gripper;
  }
  return out;
}

// The outgoing trajectory `now - last.t` past its last waypoint, carried on at
// the stored rates (rotation about the world-aligned angular rate). The gripper
// stays as sampled: held at the last waypoint.
void carry_on(const Timeline & timeline, const double now, Reference & out)
{
  const Waypoint & last = timeline.previous.back();
  const double elapsed = now - last.t;
  out.joints = last.joints + elapsed * timeline.previous_joint_rate;
  out.joint_velocity = timeline.previous_joint_rate;
  const Eigen::Vector3d linear = timeline.previous_twist.head<3>();
  const Eigen::Vector3d angular = timeline.previous_twist.tail<3>();
  out.pose = SE3(
    pinocchio::exp3(Eigen::Vector3d(elapsed * angular)) * last.pose.rotation(),
    last.pose.translation() + elapsed * linear);
  out.twist = timeline.previous_twist;
}
}  // namespace

namespace
{
bool end_rate(
  const std::vector<Waypoint> & series, const Interpolation interpolation, Vector7 & joint_rate,
  Vector6 & twist)
{
  if (series.size() < 2) {return false;}
  const std::size_t last = series.size() - 1;
  const Waypoint & start = series[last - 1];
  const Waypoint & end = series[last];
  if (!(end.t > start.t)) {return false;}
  Reference rate;
  if (interpolation != Interpolation::kLinear) {
    sample_cubic(series, last - 1, end.t, rate);
  } else {
    sample_linear(start, end, end.t, rate);
  }
  // A rate the chunk supplied outranks the curve's, as in sample_series().
  joint_rate = (start.has_joint_velocity && end.has_joint_velocity) ?
    end.joint_velocity : rate.joint_velocity;
  twist = rate.twist;
  return joint_rate.allFinite() && twist.allFinite();
}
}  // namespace

bool sample_timeline(const Timeline & timeline, const double now, Reference & out)
{
  Reference current;
  if (!sample_series(
      timeline.waypoints, timeline.space, timeline.interpolation, now, current))
  {
    return false;
  }

  if (now < timeline.blend_end && !timeline.previous.empty()) {
    Reference outgoing;
    if (sample_series(
        timeline.previous, timeline.space, timeline.interpolation, now, outgoing))
    {
      if (timeline.previous_carries_on && now >= timeline.previous.back().t) {
        carry_on(timeline, now, outgoing);
      }
      const double span = timeline.blend_end - timeline.blend_start;
      const double progress = (span > 0.0) ? (now - timeline.blend_start) / span : 1.0;
      const double rate = (span > 0.0) ? min_jerk_rate(progress) / span : 0.0;
      out = mix(outgoing, current, min_jerk(progress), rate);
      return true;
    }
  }

  out = current;
  return true;
}

}  // namespace cho_action_chunk
