#pragma once

#include "core/components.hpp"
#include "core/config.hpp"
#include "core/ecs.hpp"
#include "core/events.hpp"
#include "core/metrics.hpp"
#include "core/plugins.hpp"
#include "core/scheduler.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace simu {

// 数据主权：每个实体归属一个节点，只有归属节点修改其状态。
struct Ownership {
    int node = 0;
};

struct AuthorityState {
    int transfers = 0;
};

// 时间权威：为跨节点事件分配单调递增的序号，避免本地时钟漂移。
class TimeAuthority {
public:
    std::uint64_t ticket() { return ++ticket_; }
    void advance(double time) { time_ = std::max(time_, time); }
    double time() const { return time_; }

private:
    std::uint64_t ticket_ = 0;
    double time_ = 0.0;
};

// 简单的空间分区：按 x 坐标把世界切成等宽节点。
class NodeGrid {
public:
    NodeGrid(int count, double width) : count_(count), width_(width) {}

    int owner(double x) const {
        return std::min(count_ - 1, std::max(0, static_cast<int>(x / width_)));
    }

private:
    int count_;
    double width_;
};

inline void initialize_distributed(World& world, const ScenarioConfig& cfg, Rng& rng) {
    const auto authority = world.create();
    world.add<AuthorityState>(authority, AuthorityState{0});

    for (const auto& group : cfg.entities) {
        for (int i = 0; i < group.count; ++i) {
            const auto e = world.create();
            world.add<Position>(e, Position{rng.range(0.0, kWorldSize), rng.range(0.0, kWorldSize)});
            world.add<Velocity>(e, Velocity{rng.range(-2.0, 2.0), rng.range(-2.0, 2.0)});
            int node = 0;
            if (const auto* v = group.spawn.find("node")) node = v->as_int(0);
            world.add<Ownership>(e, Ownership{node});
        }
    }
}

inline void dist_drift_system(SystemContext& ctx) {
    auto& velocities = ctx.world.storage<Velocity>();
    for (const auto e : velocities.entities()) {
        auto* v = velocities.get(e);
        auto* p = ctx.world.get<Position>(e);
        if (!v || !p) continue;
        p->x += v->x * ctx.dt;
        p->y += v->y * ctx.dt;
        if (p->x < 0.0 || p->x > kWorldSize) v->x = -v->x;
        if (p->y < 0.0 || p->y > kWorldSize) v->y = -v->y;
    }
}

inline void dist_route_system(SystemContext& ctx) {
    static NodeGrid grid(3, kWorldSize / 3.0);
    static TimeAuthority authority;
    authority.advance(ctx.time);
    auto& owners = ctx.world.storage<Ownership>();
    for (const auto e : owners.entities()) {
        auto* owner = owners.get(e);
        const auto* p = ctx.world.get<Position>(e);
        if (!owner || !p) continue;
        const int target = grid.owner(p->x);
        if (target == owner->node) continue;
        // 跨节点迁移：由时间权威分配序号，写入事件队列按序处理。
        ctx.events.schedule(ctx.time + ctx.dt, authority.ticket() % 8, "transfer",
                            static_cast<int>(e), static_cast<double>(target));
    }
}

inline void dist_apply_system(SystemContext& ctx) {
    static TimeAuthority authority;
    ctx.events.dispatch_up_to(ctx.time, [&](const Event& event) {
        if (event.type != "transfer") return;
        auto* owner = ctx.world.get<Ownership>(static_cast<Entity>(event.entity));
        if (!owner) return;
        owner->node = static_cast<int>(event.payload);
        authority.advance(event.time);
        for (const auto e : ctx.world.storage<AuthorityState>().entities()) {
            if (auto* state = ctx.world.get<AuthorityState>(e)) ++state->transfers;
        }
    });
}

inline void dist_metrics_system(SystemContext& ctx) {
    const auto interval = std::max(1.0, ctx.config.output.interval.empty()
                                       ? 1.0 : std::stod(ctx.config.output.interval));
    const int interval_steps = std::max(1, static_cast<int>(std::lround(interval / ctx.dt)));
    if (ctx.step % interval_steps != 0) return;

    int node_counts[3] = {0, 0, 0};
    auto& owners = ctx.world.storage<Ownership>();
    for (const auto e : owners.entities()) {
        const auto* owner = owners.get(e);
        if (owner && owner->node >= 0 && owner->node < 3) ++node_counts[owner->node];
    }
    int transfers = 0;
    for (const auto e : ctx.world.storage<AuthorityState>().entities()) {
        if (const auto* state = ctx.world.get<AuthorityState>(e)) transfers = state->transfers;
    }
    ctx.metrics.record(ctx.time, {
        {"node0", static_cast<double>(node_counts[0])},
        {"node1", static_cast<double>(node_counts[1])},
        {"node2", static_cast<double>(node_counts[2])},
        {"transfers", static_cast<double>(transfers)}
    });
}

inline void register_distributed_plugins() {
    auto& registry = PluginRegistry::instance();
    registry.add("dist.drift", dist_drift_system);
    registry.add("dist.route", dist_route_system);
    registry.add("dist.apply", dist_apply_system);
    registry.add("dist.metrics", dist_metrics_system);
}

} // namespace simu
