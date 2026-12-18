#pragma once

#include "planning/rrt/rrt_fallback.hh"

namespace planning {

struct RrtScenePolicy {
    std::string kind;
    double expires_at_s;
    bool human_checks_enabled;
};

RrtScenePolicy selectRrtScenePolicy(
    std::string_view human_status, bool observed_ready, bool checks_enabled,
    bool has_capsules, double observed_expiry_s, std::optional<double> empty_until_s,
    double now_s, const std::function<bool()>& simulation_camera_optional);

struct RrtAttempt {
    std::int64_t sequence;
    std::int64_t target_generation;
    JointState start;
    JointState goal;
    double deadline_s;
};

struct RrtFeedback {
    std::string reason;
    JointPath candidate;
};

struct RrtCompletedJob {
    std::string kind;
    std::string reason;
    JointPath path;
    JointPath prepared_path;
};

struct RrtCertificateContext {
    double snapshot_expiry_s;
    double job_deadline_s;
    JointState measured;
    JointState certified_start;
    std::int64_t scene_revision;
    std::int64_t live_revision;
};

struct RrtFallbackEvent {
    std::string event;
    std::string reason;
    std::string disposition;
    std::string validation_reason;
    bool include_worker_report = false;
    std::optional<int> points;
    std::optional<int> retry;
    std::optional<double> budget_s;
    std::optional<std::int64_t> scene_revision;
};

struct RrtCoordinatorSettings {
    double fallback_budget_s = 1.2;
    double search_budget_s = .5;
    double validation_budget_s = .5;
    double retry_interval_s = 3.;
};

// Adapters own transport payloads. Candidate paths and certificate metadata
// cross this boundary as C++ values, so policy never depends on Python dicts.
class RrtFallbackPort {
public:
    virtual ~RrtFallbackPort() = default;
    virtual double now() const = 0;
    virtual bool hasWorker() const = 0;
    virtual bool workerReady() = 0;
    virtual RrtCompletedJob takeWorkerResult() = 0;
    virtual bool requestPending() const = 0;
    virtual RrtAttempt request() const = 0;
    virtual RrtAttempt attempt() const = 0;
    virtual void retainRequest() = 0;
    virtual std::optional<std::string> contextIssue() = 0;
    virtual std::optional<RrtFeedback> takeFeedback() = 0;
    virtual bool takeWaitingRetry() = 0;
    virtual void updateRequestDeadline(double deadline_s) = 0;
    virtual double captureScene() = 0;
    virtual std::int64_t capturedRevision() const = 0;
    virtual void setCandidate(const JointPath& path) = 0;
    virtual void clearCandidate() = 0;
    virtual void markManagerRetry(double not_before_s) = 0;
    virtual void submitSearch(RrtWorkWindow window, bool repair) = 0;
    virtual void continueSearch(RrtWorkWindow window) = 0;
    virtual void submitValidation(RrtWorkWindow window) = 0;
    virtual RrtCertificateContext certificateContext() const = 0;
    virtual void deliver(const JointPath& prepared, const RrtCertificateContext& certificate,
                          double expiry_s) = 0;
    virtual void reject(const std::string& reason) = 0;
};

std::optional<RrtFallbackEvent> pollRrtFallback(
    RrtCoordinatorState& state, RrtFallbackPort& runtime, const RrtCoordinatorSettings& settings);

}  // namespace planning
