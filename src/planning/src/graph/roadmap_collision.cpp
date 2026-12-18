#include "planning/graph/roadmap_collision.hh"

#include <algorithm>

namespace planning {
namespace {

template <typename Cache, typename Key>
bool checkCached(Cache& cache, const Key& key, const RoadmapCollisionCache::Check& check,
                 const RoadmapCollisionCache::RevisionCheck& check_revision,
                 const RoadmapCollisionCache::Check& scene_ready) {
    check_revision();
    if (!scene_ready()) {
        return false;
    }

    auto entry = cache.find(key);
    if (entry == cache.end()) {
        const bool valid = check();
        check_revision();
        // An expired scene cannot certify either a free or a blocked result.
        if (!scene_ready()) {
            return false;
        }
        entry = cache.emplace(key, valid).first;
    }
    check_revision();
    return entry->second;
}

}  // namespace

void RoadmapCollisionCache::beginRequest(Revision revision, int graph_size) {
    if (revision_ != revision) {
        states_.clear();
        edges_.clear();
        revision_ = revision;
    }

    // Start and goal reuse the same indices with different angles in each request.
    states_.erase(states_.lower_bound(graph_size), states_.end());
    for (auto entry = edges_.begin(); entry != edges_.end();) {
        if (entry->first.second >= graph_size) {
            entry = edges_.erase(entry);
        } else {
            ++entry;
        }
    }
}

bool RoadmapCollisionCache::stateValid(int node, const Check& check,
                                       const RevisionCheck& check_revision,
                                       const Check& scene_ready) {
    return checkCached(states_, node, check, check_revision, scene_ready);
}

bool RoadmapCollisionCache::edgeValid(int from, int to, const Check& check,
                                      const RevisionCheck& check_revision,
                                      const Check& scene_ready) {
    const auto key = std::make_pair(std::min(from, to), std::max(from, to));
    return checkCached(edges_, key, check, check_revision, scene_ready);
}

bool RoadmapCollisionCache::mayUseCandidate(int from, int to) const {
    const auto state = states_.find(to);
    const auto edge = edges_.find(std::minmax(from, to));
    return (state == states_.end() || state->second) && (edge == edges_.end() || edge->second);
}

bool RoadmapCollisionCache::hasRejectedEdge() const {
    return std::any_of(edges_.begin(), edges_.end(), [](const auto& entry) {
        return !entry.second;
    });
}

}  // namespace planning
