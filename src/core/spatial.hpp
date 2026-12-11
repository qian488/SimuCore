#pragma once

#include "core/components.hpp"
#include "core/ecs.hpp"

#include <cmath>
#include <map>
#include <utility>
#include <vector>

namespace simu {

// 演示用空间哈希：按网格分桶，把邻域查询从 O(n²) 降到局部若干桶。
class SpatialHash {
public:
    explicit SpatialHash(double cell) : cell_(cell) {}

    void rebuild(World& world) {
        buckets_.clear();
        auto& positions = world.storage<Position>();
        for (const auto e : positions.entities()) {
            if (const auto* p = positions.get(e)) {
                buckets_[key_of(p->x, p->y)].push_back(e);
            }
        }
    }

    std::vector<Entity> query(double x, double y, double radius) const {
        std::vector<Entity> out;
        const int cx = static_cast<int>(std::floor(x / cell_));
        const int cy = static_cast<int>(std::floor(y / cell_));
        const int span = static_cast<int>(std::ceil(radius / cell_));
        for (int dx = -span; dx <= span; ++dx) {
            for (int dy = -span; dy <= span; ++dy) {
                const auto it = buckets_.find({cx + dx, cy + dy});
                if (it == buckets_.end()) continue;
                out.insert(out.end(), it->second.begin(), it->second.end());
            }
        }
        return out;
    }

private:
    using Key = std::pair<int, int>;

    Key key_of(double x, double y) const {
        return {static_cast<int>(std::floor(x / cell_)), static_cast<int>(std::floor(y / cell_))};
    }

    double cell_;
    std::map<Key, std::vector<Entity>> buckets_;
};

} // namespace simu
