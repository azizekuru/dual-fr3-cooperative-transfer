#pragma once
// Named thresholds shared by both arm nodes. Each value is a design decision;
// the comment states why it has this size. Change them here, not inline.

#include <array>
#include <cstddef>

namespace prism_test::limits {

// --- Straight (fine) paths -------------------------------------------------
// Joint-limit margin every checked fine-path state keeps (rad, ~2.9 deg).
// Leaves room for controller tracking error and for the next straight path.
constexpr double kFinePathJointMargin=.05;
// Largest joint change between consecutive fine-path points (rad). A bigger
// step means IK jumped to another branch instead of following the line.
constexpr double kMaxJointStep=.02;

// --- Pregrasp candidates ----------------------------------------------------
// IK candidates and seeds start with more margin than a fine path needs
// (rad), so the following straight paths have room before 0.05 rad.
constexpr double kCandidateJointMargin=.07;
// Left carry margin (rad, smallest joint margin of the table route):
// below kWeakCarryMargin the search looks at more candidates; at or above
// kGoodCarryMargin the search stops (and the posture may become a seed).
constexpr double kWeakCarryMargin=.08;
constexpr double kGoodCarryMargin=.10;
constexpr std::size_t kNormalCandidates=3;
constexpr std::size_t kWeakCandidates=6;

// --- Timing -----------------------------------------------------------------
// When the requested time scaling fails its re-check, TOTG is tried at these
// fractions of the scale before the stop-and-go exact-path timing, which
// halts every <=20 waypoints and can be about ten times slower.
constexpr std::array<double,3> kTimingStepDown{.7,.5,.35};

// --- Free (empty-hand, OMPL) motions ---------------------------------------
// OMPL is randomised and a plan costs ~0.03 s: keep the shortest of this many.
constexpr int kFreeRouteCandidates=5;
// Joint velocity/acceleration scaling. Fast is used only when every state of
// the planned route keeps kFreeFastClearance from the world (shelves, table,
// objects); otherwise the whole route keeps the slow, original scaling.
constexpr double kFreeSlowVelocity=.15;
constexpr double kFreeSlowAcceleration=.10;
constexpr double kFreeFastVelocity=.30;
constexpr double kFreeFastAcceleration=.20;
// speed_stage1 (combined profile) open-space scaling.
constexpr double kFreeStage1Velocity=.45;
constexpr double kFreeStage1Acceleration=.30;
constexpr double kFreeFastClearance=.05;  // m

// --- Realistic speed (opt-in, FR3_REAL_SPEED=1) ------------------------------
// Closer to what a real FR3 cell runs, still below the FR3 limits
// (2.62 rad/s, about 10 rad/s^2 per joint). The MoveIt joint limits here use
// 2.5 rad/s^2, so 0.70 gives 1.75 rad/s^2. Near obstacles the adaptive slow
// scaling above still applies.
constexpr double kRealFreeVelocity=.55;
constexpr double kRealFreeAcceleration=.70;
// Held-object paths: joint scale for transit legs, hand speed caps, and the
// object limits of the object-limited timing. At 0.5 m/s^2 and 0.8-1.0 rad/s
// (rad/s^2) the prism turned about 0.5 deg in the simulated friction grasp
// and failed the tilt checks (0.2 deg at the old limits), so the
// accelerations and the turn rate were halved. At 0.25 m/s^2 (pure linear)
// it still turned 0.46 deg on the table carry, so the simulated grasp sets
// the limit: about 0.2 deg + 1 deg per m/s^2. 0.15 m/s^2 and 0.30 rad/s^2
// keep it near 0.35 deg (limit 0.5 deg). Precision legs (grasp entry, lift,
// insertion, seating) keep their own slow scales.
// The transit joint scale stays at the old 0.10: the object-limited timing
// only speeds a path up while the object stays within the limits below, but a
// path whose base timing already exceeds them keeps that base timing. With a
// base of 0.20 the turning legs kept it, unchecked (0.57-0.78 rad/s), and the
// prism turned 0.5-0.7 deg in the grasp.
constexpr double kRealCarryScale=.10;
constexpr double kRealCarryLinear=.30;   // m/s
constexpr double kRealCarryAngular=.40;  // rad/s
constexpr double kRealObjectAccel=.15;   // m/s^2
constexpr double kRealObjectAngularAccel=.30;  // rad/s^2

}  // namespace prism_test::limits
