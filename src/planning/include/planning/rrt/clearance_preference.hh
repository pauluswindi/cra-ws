#pragma once

#include "planning/joint_state.hh"

#include <functional>
#include <optional>
#include <string>

namespace planning {

struct ClearanceScore {
    double minimum_m;
    double start_m;
    double goal_m;
    double length_rad;
};

// Validate each edge and measure the narrowest clearance along it.
std::optional<ClearanceScore> scorePathClearance(
    const JointPath& path, double sample_step_rad, const std::function<bool()>& alive,
    const std::function<bool(const JointState&, const JointState&)>& edge_valid,
    const std::function<std::optional<double>(const JointState&)>& sample_clearance);

double effectiveClearancePreference(double requested_m, double safety_margin_m,
                                    double start_clearance_m, double goal_clearance_m);

enum class ClearanceChoice { RetainBaseline, SelectCandidate, LengthCapExceeded };

ClearanceChoice compareClearance(double baseline_clearance_m, double baseline_length_rad,
                                 double candidate_clearance_m, double candidate_length_rad,
                                 double max_length_ratio);

struct ClearancePreferenceSettings {
    double preferred_clearance_m = .07;
    double max_length_ratio = 1.25;
    double sample_step_rad = .01;
    double search_budget_s = .8;
};

struct ClearanceCandidate {
    JointPath path;
    std::string reason;
};

struct ClearanceSelection {
    JointPath path;
    std::string reason = "EVALUATING";
    std::string selection;
    std::string candidate_reason = "NOT_TRIED";
    std::optional<ClearanceScore> baseline_score;
    std::optional<ClearanceScore> candidate_score;
    std::optional<ClearanceScore> selected_score;
    double effective_preference_m = 0.;
    std::size_t clearance_samples = 0;
};

// The caller supplies one immutable scene and a cooperative deadline. Preference
// can reject a valid candidate, but cannot relax mandatory collision checking.
ClearanceSelection selectClearancePath(
    const JointPath& baseline, const ClearancePreferenceSettings& settings,
    double safety_margin_m, const std::function<std::string()>& interruption,
    const std::function<double()>& remaining_seconds,
    const std::function<bool(const JointState&, const JointState&)>& edge_valid,
    const std::function<std::optional<double>(const JointState&)>& sample_clearance,
    const std::function<ClearanceCandidate(double, double)>& search_candidate);

}  // namespace planning
