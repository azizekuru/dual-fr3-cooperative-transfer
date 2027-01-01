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

}  // namespace prism_test::limits
