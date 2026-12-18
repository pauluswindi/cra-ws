#include "planning/rrt/clearance_preference.hh"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace planning {

std::optional<ClearanceScore> scorePathClearance(
    const JointPath& path, double sample_step_rad, const std::function<bool()>& alive,
    const std::function<bool(const JointState&, const JointState&)>& edge_valid,
    const std::function<std::optional<double>(const JointState&)>& sample_clearance
) {
    if (path.size() < 2 || !std::isfinite(sample_step_rad) || sample_step_rad <= 0.0) {
        return std::nullopt;
    }
    ClearanceScore score{std::numeric_limits<double>::infinity(), 0.0, 0.0, 0.0};
    for (std::size_t edge = 1; edge < path.size(); ++edge) {
        const auto& start = path[edge - 1];
        const auto& goal = path[edge];
        if (!alive()) return std::nullopt;
        const bool valid = edge_valid(start, goal);
        if (!alive() || !valid) return std::nullopt;

        JointState delta;
        double max_delta_rad = 0.0;
        double length_squared = 0.0;
        for (std::size_t joint = 0; joint < delta.size(); ++joint) {
            delta[joint] = goal[joint] - start[joint];
            if (!std::isfinite(delta[joint])) return std::nullopt;
            max_delta_rad = std::max(max_delta_rad, std::abs(delta[joint]));
            length_squared += delta[joint] * delta[joint];
        }
        const double required = std::ceil(max_delta_rad / sample_step_rad);
        if (required >= static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
            return std::nullopt;
        }
        const auto steps = std::max<std::int64_t>(1, static_cast<std::int64_t>(required));
        for (std::int64_t sample = 0; sample <= steps; ++sample) {
            if (!alive()) return std::nullopt;
            const double fraction = static_cast<double>(sample) / steps;
            JointState point;
            for (std::size_t joint = 0; joint < point.size(); ++joint) {
                point[joint] = start[joint] + fraction * delta[joint];
            }
            const auto clearance_m = sample_clearance(point);
            if (!alive() || !clearance_m || !std::isfinite(*clearance_m)) return std::nullopt;
            if (edge == 1 && sample == 0) score.start_m = *clearance_m;
            score.goal_m = *clearance_m;
            score.minimum_m = std::min(score.minimum_m, *clearance_m);
        }
        score.length_rad += std::sqrt(length_squared);
    }
    return score;
}

double effectiveClearancePreference(double requested_m, double safety_margin_m,
                                    double start_clearance_m, double goal_clearance_m) {
    // Fixed endpoints cap the best possible clearance along any alternative.
    constexpr double kEndpointAllowanceM = 1e-6;
    return std::max(safety_margin_m, std::min({requested_m,
                    start_clearance_m - kEndpointAllowanceM, goal_clearance_m - kEndpointAllowanceM}));
}

ClearanceChoice compareClearance(double baseline_clearance_m, double baseline_length_rad,
                                 double candidate_clearance_m, double candidate_length_rad,
                                 double max_length_ratio) {
    if (candidate_length_rad > max_length_ratio * baseline_length_rad + 1e-12) {
        return ClearanceChoice::LengthCapExceeded;
    }
    if (candidate_clearance_m > baseline_clearance_m + 1e-9) {
        return ClearanceChoice::SelectCandidate;
    }
    return ClearanceChoice::RetainBaseline;
}

ClearanceSelection selectClearancePath(
    const JointPath& baseline, const ClearancePreferenceSettings& settings,
    double safety_margin_m, const std::function<std::string()>& interruption,
    const std::function<double()>& remaining_seconds,
    const std::function<bool(const JointState&, const JointState&)>& edge_valid,
    const std::function<std::optional<double>(const JointState&)>& sample_clearance,
    const std::function<ClearanceCandidate(double, double)>& search_candidate
) {
    if (!std::isfinite(settings.preferred_clearance_m) ||
        settings.preferred_clearance_m <= 0. || settings.preferred_clearance_m < safety_margin_m ||
        !std::isfinite(settings.max_length_ratio) || settings.max_length_ratio < 1. ||
        !std::isfinite(settings.sample_step_rad) || settings.sample_step_rad <= 0. ||
        !std::isfinite(settings.search_budget_s) || settings.search_budget_s <= 0.) {
        throw std::invalid_argument("Invalid clearance preference settings");
    }
    ClearanceSelection result;
    const auto alive = [&] {
        if (result.reason != "EVALUATING") return false;
        const auto reason = interruption();
        if (!reason.empty()) result.reason = reason;
        return result.reason == "EVALUATING";
    };
    const auto score = [&](const JointPath& path) {
        return scorePathClearance(path, settings.sample_step_rad, alive, edge_valid,
            [&](const JointState& point) {
                ++result.clearance_samples;
                return sample_clearance(point);
            });
    };
    const auto fail = [&](const char* reason) {
        if (alive()) result.reason = reason;
        result.path.clear();
        return result;
    };
    bool moving = false;
    if (baseline.size() < 2) return fail("INVALID_INPUT");
    for (std::size_t index = 0; index < baseline.size(); ++index) {
        for (double joint : baseline[index]) {
            if (!std::isfinite(joint)) return fail("INVALID_INPUT");
        }
        if (index > 0 && baseline[index] != baseline[index - 1]) moving = true;
    }
    if (!moving) return fail("INVALID_INPUT");
    result.baseline_score = score(baseline);
    if (!result.baseline_score) return fail("BASELINE_INVALID");
    result.path = baseline;
    result.selection = "BASELINE_RETAINED";
    result.effective_preference_m = effectiveClearancePreference(
        settings.preferred_clearance_m, safety_margin_m,
        result.baseline_score->start_m, result.baseline_score->goal_m);
    if (result.baseline_score->minimum_m < result.effective_preference_m) {
        if (!alive()) return fail("TIME_BUDGET_EXHAUSTED");
        // Reserve half the remaining time for scoring and final certification.
        const double allowance_s = std::min(settings.search_budget_s, remaining_seconds() * .5);
        if (allowance_s <= 0.) return fail("TIME_BUDGET_EXHAUSTED");
        auto candidate = search_candidate(result.effective_preference_m, allowance_s);
        result.candidate_reason = candidate.reason;
        if (!alive()) return fail("TIME_BUDGET_EXHAUSTED");
        if (candidate.reason == "COLLISION_CHECK_ERROR") return fail("COLLISION_CHECK_ERROR");
        if (!candidate.path.empty() && (candidate.path.front() != baseline.front() ||
                                       candidate.path.back() != baseline.back())) {
            candidate.path.clear();
            result.candidate_reason = "ENDPOINT_MISMATCH";
        }
        if (!candidate.path.empty()) {
            result.candidate_score = score(candidate.path);
            if (!result.candidate_score) {
                if (!alive()) return fail("TIME_BUDGET_EXHAUSTED");
                result.candidate_reason = "CANDIDATE_INVALID";
            } else {
                const auto choice = compareClearance(
                    result.baseline_score->minimum_m, result.baseline_score->length_rad,
                    result.candidate_score->minimum_m, result.candidate_score->length_rad,
                    settings.max_length_ratio);
                if (choice == ClearanceChoice::SelectCandidate) {
                    result.path = std::move(candidate.path);
                    result.selection = "CLEARER_PATH_SELECTED";
                } else if (choice == ClearanceChoice::LengthCapExceeded) {
                    result.candidate_reason = "LENGTH_CAP_EXCEEDED";
                }
            }
        }
    } else {
        result.candidate_reason = "PREFERENCE_ALREADY_MET";
    }
    result.selected_score = score(result.path);
    if (!result.selected_score) return fail("FINAL_PATH_INVALID");
    if (!alive()) return fail("TIME_BUDGET_EXHAUSTED");
    result.reason = "NONE";
    return result;
}

}  // namespace planning
