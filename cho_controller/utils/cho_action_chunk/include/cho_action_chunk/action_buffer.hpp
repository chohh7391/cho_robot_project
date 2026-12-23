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

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "cho_action_chunk/types.hpp"

namespace cho_action_chunk
{
// How the reference moves BETWEEN two waypoints.
//
// The action grid is 15-50 Hz and the hosts control at 750-1000 Hz, so the
// sampler draws most of every reference: everything between two waypoints.
//
//   kLinear - straight segments: joints and translation lerp, the pose follows
//             a screw. Continuous in position only, so the velocity steps at
//             every waypoint. Measured in MuJoCo (Franka, 15 Hz waypoints),
//             +-30 rad/s^2 of desired acceleration at every step.
//   kPchip  - a cubic Hermite spline with shape-preserving (Fritsch-Butland)
//             slopes per axis: continuous in velocity, and never past a
//             neighbouring waypoint, so a joint reference cannot overshoot
//             toward a limit the waypoints stay inside. Each slope depends only
//             on its two neighbours, which also keeps a noisy waypoint local.
//   kSpline - the cubic spline through the chunk's waypoints with
//             'not-a-knot' ends (scipy CubicSpline's default): continuous in
//             velocity AND acceleration, and the closest of the three to a
//             smooth policy's own path (it reproduces any cubic exactly).
//             Between waypoints it may swing past them, as any C2 spline does.
//   kPolyFit - VLA-RAIL's intra-chunk stage (arXiv 2512.24673): one
//             least-squares polynomial in time per chunk (Params::poly_degree,
//             3 by default), per axis. It does NOT pass through the waypoints,
//             so step-to-step noise in a sampled policy's chunk (flow matching,
//             diffusion) is averaged out instead of turned into acceleration;
//             a path the polynomial can follow is kept as it is, and one it
//             cannot (a chunk that reaches and turns back within its horizon,
//             for a low degree) is cut short. Drawn with the cubic sampler from
//             the polynomial's values and slopes at each waypoint, which
//             reproduces a polynomial of degree 3 or less exactly. A chunk with
//             no more waypoints than poly_degree + 1 falls back to kSpline.
//
// The interpolating cubics pass through every waypoint at its own time and add
// no lag. Rotation is a cubic in the tangent space of each segment's start with
// the same kind of slopes (for kSpline and kPolyFit, from a spline or a fit of
// the chunk's rotation vectors about its first waypoint), matched exactly in
// world angular rate at every knot.
enum class Interpolation : std::uint8_t {kLinear, kPchip, kSpline, kPolyFit};

// Fail-closed like the other parse_* functions: "linear", "pchip", "spline" or
// "polyfit", nothing else.
bool parse_interpolation(const std::string & text, Interpolation & out);

// Time-indexed action buffer and its sampler.
//
// Buffer and sampler are one class on purpose: sampling is a query over the same
// waypoints splicing maintains, and splitting them would only mean handing the
// vector across an interface.
//
// The two properties that make this different from the queue-as-clock design in
// LeRobot's async_inference (and from the integer-multiple interpolator in its
// newer rollout backend):
//
//   1. Waypoints carry ABSOLUTE times, so a chunk is spliced onto the timeline at
//      the instant it was planned for, not restarted from index 0 on arrival.
//      Arrival-time restart makes the robot replay the prefix it already executed
//      during inference, which is the lurch the historical EMA filter was masking.
//   2. sample() takes a time, not a pop. The hosts run at 750-1000 Hz against a
//      30-50 Hz action grid, so anything index-based leaves a visible staircase.
// The buffered timeline as a plain value.
//
// Split out from ActionBuffer so the same sampling code serves both threads.
// splice() allocates, so it belongs on the executor; sample_timeline() only
// reads, so the host can publish a Timeline snapshot through its own
// RealtimeBuffer and have the control loop sample it without allocating.
struct Timeline
{
  // Ascending in t. Holds nothing before the last splice instant except the one
  // waypoint the segment containing it starts from.
  std::vector<Waypoint> waypoints;
  // Outgoing trajectory, retained only for the blend window: what the timeline
  // was emitting at the splice, pruned the same way. See
  // ActionBuffer::Params::blend_duration.
  std::vector<Waypoint> previous;
  double blend_start {0.0};
  double blend_end {0.0};
  // The outgoing trajectory carries on past its last waypoint, inside the blend
  // window, at the rate it reached that waypoint with, instead of holding it.
  // Set under kPolyFit when the splice came no later than that waypoint (within
  // ActionBuffer::kCarryOnTolerance), i.e. while the outgoing trajectory was
  // still moving; a splice after it blends from the hold the reference already
  // stands at. See ActionBuffer::Params::blend_duration.
  bool previous_carries_on {false};
  Vector7 previous_joint_rate {Vector7::Zero()};
  // Linear then angular, world-aligned, like Reference::twist.
  Vector6 previous_twist {Vector6::Zero()};
  ActionSpace space {ActionSpace::kTask};
  // Carried in the snapshot because sample_timeline() sees nothing else.
  Interpolation interpolation {Interpolation::kSpline};
};

// Reference at absolute time `now`. False when `timeline` holds no waypoints.
//
// Past the end of the horizon the position is held at the last waypoint and the
// velocity is ZERO -- never the last segment's velocity. A nonzero dq_des with
// no path left keeps the MIT drive's kd*(dq_des - dq) term pushing against a
// stationary target.
//
// Allocation-free and const: safe to call from a real-time loop on a snapshot.
bool sample_timeline(const Timeline & timeline, double now, Reference & out);

class ActionBuffer
{
public:
  struct Params
  {
    // Weight on the NEW value where an incoming waypoint lands on the same time
    // slot as a buffered one. 1.0 is LeRobot's `latest_only`; its default
    // `weighted_average` is 0.7. Kept separate from blend_duration: this decides
    // WHAT value a slot holds, blend_duration decides how the reference REACHES
    // it. Averaging alone still steps, which on a servo bus is absorbed by the
    // drive but on a torque-controlled arm is a reference discontinuity.
    double aggregate_weight {1.0};

    // Minimum-jerk blend from the outgoing trajectory to the new chunk's, over
    // this many seconds from the splice instant. 0 disables it, giving a hard
    // splice. This blends two TRAJECTORIES, not a frozen value against a
    // trajectory: freezing would lag behind the motion for the whole window.
    // The weight is 10s^3 - 15s^4 + 6s^5 (deoxys' min-jerk interpolator): flat
    // in its first AND second derivative at both ends.
    //
    // What that buys depends on where the splice lands:
    //   - no blend running: the outgoing trajectory is the old waypoints, and
    //     the reference has neither a position, a velocity nor an acceleration
    //     step at either end of the window.
    //   - inside a window still running from an earlier splice (chunks closer
    //     together than this duration): the outgoing trajectory is what was
    //     being EMITTED -- that blend -- re-expressed as knots carrying its
    //     position and velocity. Position stays continuous under every
    //     interpolation and velocity under pchip and spline; acceleration may
    //     step at the splice, by the difference between that cubic and the
    //     blend it stands in for. Before this, the window restarted from the
    //     pre-blend trajectory, a position step of (1 - w(T/duration)) of the
    //     gap: 21% at 0.1 s and 79% at 0.2 s for 15 Hz chunks.
    //
    // Where the outgoing trajectory's last waypoint falls inside the window --
    // a chunk that arrives as the previous one runs out, as with a bridge that
    // plays every step of a chunk before the next -- the trajectory holds that
    // waypoint, its rate dropping to zero there, and the reference stalls:
    // constant 0.05 m/s chunks played end to end stopped at every chunk
    // boundary, a 10 m/s^2 step at 200 Hz and 3.4 mm behind at 0.25 s. Under
    // kPolyFit it carries on at the rate it reached that waypoint with instead
    // (Timeline::previous_carries_on); under the interpolating samplers that
    // rate is the curve's noisiest, and carrying it on cost more than the stall
    // (set_carry_on() in action_buffer.cpp has the measurement).
    double blend_duration {0.0};

    // Between-waypoint interpolation; see Interpolation.
    Interpolation interpolation {Interpolation::kSpline};

    // Degree of the least-squares polynomial under kPolyFit, in
    // [1, kMaxPolyDegree]; 3 is VLA-RAIL's. Read by no other interpolation.
    int poly_degree {3};

    // Slot-match tolerance for aggregation, as a fraction of control_dt. Chunks
    // from different observation times sit on different grids, so exact equality
    // would never match and aggregate_weight would silently never apply.
    double slot_tolerance {0.5};
  };

  struct SpliceResult
  {
    // Waypoints admitted to the timeline (excludes the retained segment origin).
    // 0 means the timeline was left unchanged; see splice().
    std::size_t admitted {0};
    // Waypoints whose execution time had already passed on arrival.
    std::size_t dropped_past {0};
    // The incoming chunk changed action space, so the timeline was cleared.
    // Nothing here touches the ReferenceLimiter: the host re-seeds it, with
    // seed_with_rates(), on the first control cycle whose sampled
    // Reference::space differs from the previous cycle's -- that cycle, on the
    // control thread, not this splice on the executor, is where the switch
    // reaches the reference. See ReferenceLimiter.
    bool space_reset {false};
  };

  // Highest Params::poly_degree a host may set. The fit's normal equations are
  // solved by QR on times scaled to [0, 1], well conditioned this far.
  static constexpr int kMaxPolyDegree = 7;

  // How far past the outgoing trajectory's last waypoint a splice may come and
  // still count as arriving while it moves: far below any control period, above
  // a double's resolution at ROS-time magnitudes (2.4e-7 s at 1.8e9 s).
  static constexpr double kCarryOnTolerance = 1e-6;

  // How far behind a splice's `now` the timeline can still be sampled [s]. The
  // host's control clock runs behind the arrival clock by up to the limiter's
  // clock rebase, past which it starts again from it.
  static constexpr double kSampleLag = 0.1;

  ActionBuffer() = default;
  explicit ActionBuffer(const Params & params) : params_(params)
  {
    timeline_.interpolation = params.interpolation;
  }

  void set_params(const Params & params)
  {
    params_ = params;
    timeline_.interpolation = params.interpolation;
  }
  const Params & params() const {return params_;}

  void reset();

  // Splice `incoming` (ascending in t, as produced by decode()) onto the
  // timeline at `now`. `control_dt` is the chunk's waypoint spacing, used only
  // for the slot-match tolerance.
  //
  // Waypoints before `now` are dropped from both `waypoints` and `previous`,
  // except the last one, the origin of the segment `now` lies in. Samples at or
  // after `now` are unchanged by that; samples before the retained origin are
  // not kept. The control loop never asks for those. ema_seed() can: it samples
  // one waypoint before a chunk's first, and when inference latency puts that
  // behind the origin retained at the previous splice it returns false, so that
  // chunk is not chained (only matters with chunk_ema_factor < 1, on absolute
  // chunks). The timeline therefore stays at about one chunk instead of growing
  // by one every splice.
  //
  // A chunk with no waypoint at or after `now` (admitted == 0) changes nothing:
  // waypoints, action space and blend stay as they were, and only dropped_past
  // reports it. Spliced, it would replace the buffered horizon with its own
  // last, already-played waypoint.
  SpliceResult splice(
    const std::vector<Waypoint> & incoming, ActionSpace space, double now, double control_dt);

  // Convenience wrapper over sample_timeline() for single-threaded callers and
  // tests.
  bool sample(double now, Reference & out) const {return sample_timeline(timeline_, now, out);}

  // Snapshot to hand to the control loop.
  const Timeline & timeline() const {return timeline_;}

  bool empty() const {return timeline_.waypoints.empty();}
  std::size_t size() const {return timeline_.waypoints.size();}
  ActionSpace space() const {return timeline_.space;}
  // Time of the last buffered waypoint; 0 when empty.
  double horizon_end() const;
  double remaining_horizon(double now) const;

private:
  Params params_ {};
  Timeline timeline_ {};
  bool space_set_ {false};
};

}  // namespace cho_action_chunk
