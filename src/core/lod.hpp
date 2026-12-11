#pragma once

#include "core/components.hpp"
#include "core/ecs.hpp"
#include "core/plugins.hpp"
#include "core/scheduler.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace simu {

// LOD 级别：0 核心区全精度，1 中景简化，2 远景只做统计代理。
struct Lod {
    int level = 0;
};

class LodManager {
public:
    LodManager(double center_x, double center_y, double core_radius, double mid_radius)
        : center_x_(center_x), center_y_(center_y),
          core_radius_(core_radius), mid_radius_(mid_radius) {}

    int level_of(double x, double y) const {
        const double distance = std::hypot(x - center_x_, y - center_y_);
        if (distance <= core_radius_) return 0;
        if (distance <= mid_radius_) return 1;
        return 2;
    }

private:
    double center_x_;
    double center_y_;
    double core_radius_;
    double mid_radius_;
};

inline void lod_assign_system(SystemContext& ctx) {
    LodManager manager(kWorldSize / 2.0, kWorldSize / 2.0, 15.0, 35.0);
    auto& lods = ctx.world.storage<Lod>();
    for (const auto e : lods.entities()) {
        auto* lod = lods.get(e);
        const auto* p = ctx.world.get<Position>(e);
        if (lod && p) lod->level = manager.level_of(p->x, p->y);
    }
}

inline int lod_level_of(const World& world, Entity e) {
    const auto* lod = world.get<Lod>(e);
    return lod ? lod->level : 0;
}

inline void register_lod_plugins() {
    PluginRegistry::instance().add("lod.assign", lod_assign_system);
}

} // namespace simu
