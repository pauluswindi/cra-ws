#include "planning/path/recovery_paths.hh"

#include <algorithm>
#include <cmath>

namespace planning {
namespace {
bool withinDelta(const JointState& a, const JointState& b, double max_delta_rad) {
    for (size_t joint = 0; joint < a.size(); ++joint) {
        if (std::abs(a[joint] - b[joint]) > max_delta_rad) return false;
    }
    return true;
}

}

MarginRetreat findMarginRetreat(
    const JointState& start, int max_steps, double step_rad, double max_delta_rad,
    double margin_m, double min_gain_m,
    const std::function<std::optional<MarginState>(const JointState&)>& state_at,
    const std::function<bool(const JointState&, const JointState&)>& transition_valid,
    const std::function<bool(const JointState&)>& state_valid,
    const std::function<std::string(const JointState&)>& diagnose,
    const std::function<bool()>& human_ready, const std::function<bool()>& revision_current) {
    MarginRetreat result;
    auto read = [&](const JointState& q) {
        ++result.endpoint_checks;
        return state_at(q);
    };
    auto check = [&](const JointState& a, const JointState& b) {
        ++result.transition_checks;
        return transition_valid(a, b);
    };

    auto state = read(start);
    if (!state || state->status != "NEAR") {
        result.reason = diagnose(start);
        return result;
    }
    const double initial_clearance_m = state->clearance_m;
    result.initial_clearance_m = initial_clearance_m;
    result.final_clearance_m = initial_clearance_m;
    result.gain_m = 0.;
    JointState current = start;
    auto finish = [&] {
        result.reason = "NONE";
        result.path = {start, current};
    };
    auto checkFinal = [&] {
        result.final_transition_valid = check(start, current);
        return *result.final_transition_valid;
    };

    struct Candidate {
        JointState q;
        MarginState state;
        double gain_m;
    };
    for (int step = 0; step < max_steps; ++step) {
        std::vector<Candidate> candidates;
        JointState grad{};
        int active_joints = 0;
        for (size_t joint = 0; joint < current.size(); ++joint) {
            double best_dg = 0., best_dir = 0.;
            for (const double sign : {-1., 1.}) {
                auto q = current;
                q[joint] += sign * step_rad;
                if (!withinDelta(q, start, max_delta_rad)) continue;
                auto next = read(q);
                if (!next) {
                    if (!human_ready() || !revision_current()) {
                        result.reason = !human_ready() ? "HUMAN_DATA_UNKNOWN" : "ENVIRONMENT_CHANGED";
                        return result;
                    }
                    continue;
                }
                const double gain_m = next->clearance_m - state->clearance_m;
                if (gain_m > best_dg) {
                    best_dg = gain_m;
                    best_dir = sign * gain_m;
                }
                if (gain_m <= 1e-6 || !nonWorseningPairs(*state, *next, margin_m)) continue;
                candidates.push_back({q, std::move(*next), gain_m});
            }
            if (best_dg > 1e-6) {
                grad[joint] = best_dir;
                ++active_joints;
            }
        }
        if (active_joints >= 2) {
            double max_abs = 0.;
            for (const double g : grad) max_abs = std::max(max_abs, std::abs(g));
            if (max_abs > 1e-12) {
                auto q_grad = current;
                for (size_t j = 0; j < current.size(); ++j)
                    q_grad[j] += (grad[j] / max_abs) * step_rad;
                if (withinDelta(q_grad, start, max_delta_rad)) {
                    auto next = read(q_grad);
                    if (!next) {
                        if (!human_ready() || !revision_current()) {
                            result.reason =
                                !human_ready() ? "HUMAN_DATA_UNKNOWN" : "ENVIRONMENT_CHANGED";
                            return result;
                        }
                    } else {
                        const double gain_m = next->clearance_m - state->clearance_m;
                        if (gain_m > 1e-6 && nonWorseningPairs(*state, *next, margin_m))
                            candidates.push_back({q_grad, std::move(*next), gain_m});
                    }
                }
            }
        }
        result.screened_candidates += candidates.size();
        std::stable_sort(candidates.begin(), candidates.end(),
                         [](const auto& a, const auto& b) { return a.gain_m > b.gain_m; });
        const auto best = std::find_if(candidates.begin(), candidates.end(),
                                       [&](const Candidate& c) { return check(current, c.q); });
        if (!human_ready() || !revision_current()) {
            result.reason = !human_ready() ? "HUMAN_DATA_UNKNOWN" : "ENVIRONMENT_CHANGED";
            return result;
        }
        if (best == candidates.end()) {
            result.stop_condition = "NO_MONOTONIC_STEP";
            break;
        }
        current = best->q;
        state = std::move(best->state);
        ++result.steps;
        result.final_clearance_m = state->clearance_m;
        result.gain_m = state->clearance_m - initial_clearance_m;
        if (state->clearance_m > margin_m + min_gain_m && state_valid(current) &&
            checkFinal() && revision_current()) {
            result.stop_condition = "MARGIN_CLEARED";
            finish();
            return result;
        }
    }
    if (!result.stop_condition) result.stop_condition = "STEP_LIMIT";
    // A sequence of short edges never authorizes execution of the straight shortcut.
    if (*result.gain_m >= min_gain_m && checkFinal() && revision_current() && human_ready()) {
        finish();
        return result;
    }
    if (!human_ready()) result.reason = "HUMAN_DATA_UNKNOWN";
    else if (!revision_current()) result.reason = "ENVIRONMENT_CHANGED";
    else if (*result.stop_condition == "NO_MONOTONIC_STEP") result.reason = "NO_MONOTONIC_STEP";
    else result.reason = "SEARCH_BUDGET_EXHAUSTED";
    return result;
}

JointPath findContactRetreat(
    const JointState& start, int max_steps, double step_rad, double margin_m,
    const std::array<bool, 5>& limited, const JointState& lower, const JointState& upper,
    const std::function<std::optional<ContactState>(const JointState&)>& state_at,
    const std::function<bool(const JointState&, const JointState&, const ContactState&)>& transition_valid,
    const std::function<bool(const JointState&)>& state_valid,
    const std::function<bool()>& revision_current) {
    auto state = state_at(start);
    if (!state || state->status == "CLEAR") return {};
    auto deficit = [margin_m](const ContactState& state) {
        double total = 0;
        for (const auto& pair : state.pairs) total += margin_m - pair.second;
        return total;
    };

    JointPath path{start};
    for (int step = 0; step < max_steps; ++step) {
        const auto current = path.back();
        const double old_deficit = deficit(*state);
        double best_improvement = 1e-5;
        JointState best_q;
        std::optional<ContactState> best;
        for (size_t joint = 0; joint < current.size(); ++joint) {
            for (const double sign : {-1., 1.}) {
                auto q = current;
                q[joint] += sign * step_rad;
                if (limited[joint] && !(lower[joint] <= q[joint] && q[joint] <= upper[joint]))
                    continue;
                if (!transition_valid(current, q, *state)) continue;
                auto next = state_at(q);
                if (!next) continue;
                const double improvement = old_deficit - deficit(*next);
                if (improvement > best_improvement) {
                    best_q = q;
                    best = std::move(next);
                    best_improvement = improvement;
                }
            }
        }
        if (!revision_current() || !best) return {};
        path.push_back(best_q);
        state = std::move(best);
        if (state->status == "CLEAR") {
            if (revision_current() && state_valid(best_q)) return path;
            return {};
        }
    }
    return {};
}
}
