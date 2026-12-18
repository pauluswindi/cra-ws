#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <utility>

namespace planning {

// Reuse static roadmap certificates only within the same scene revision.
class RoadmapCollisionCache {
public:
    using Revision = std::int64_t;
    using Check = std::function<bool()>;
    using RevisionCheck = std::function<void()>;

    void beginRequest(Revision revision, int graph_size);
    std::optional<Revision> revision() const { return revision_; }
    bool stateValid(int node, const Check& check, const RevisionCheck& check_revision,
                    const Check& scene_ready);
    bool edgeValid(int from, int to, const Check& check, const RevisionCheck& check_revision,
                   const Check& scene_ready);
    bool mayUseCandidate(int from, int to) const;
    bool hasRejectedEdge() const;

private:
    std::optional<Revision> revision_;
    std::map<int, bool> states_;
    std::map<std::pair<int, int>, bool> edges_;
};

}  // namespace planning
