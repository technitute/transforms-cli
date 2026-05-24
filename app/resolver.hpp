#pragma once

#include <algorithm>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "transforms/rigid_transform.hpp"

namespace app {

// Walk from 'to' up toward 'from' using the parent map, collecting transforms
// along the way. Returns them ordered from 'from' → 'to' ready for chain().
inline std::vector<transforms::RigidTransform> resolve_path(
    const std::unordered_map<std::string, transforms::RigidTransform>& frame_transforms,
    const std::unordered_map<std::string, std::string>& frame_parents,
    const std::string& from,
    const std::string& to)
{
    std::vector<transforms::RigidTransform> path;
    std::unordered_set<std::string> visited;
    std::string current = to;

    while (current != from) {
        if (!visited.insert(current).second) {
            throw std::runtime_error("cycle detected in frame graph at '" + current + "'");
        }
        auto it = frame_transforms.find(current);
        if (it == frame_transforms.end()) {
            throw std::runtime_error(
                "no path from '" + from + "' to '" + to +
                "': reached '" + current + "' which has no defined transform");
        }
        path.push_back(it->second);
        current = frame_parents.at(current);
    }

    std::ranges::reverse(path);
    return path;
}

} // namespace app
