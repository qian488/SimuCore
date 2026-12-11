#pragma once

#include "core/components.hpp"
#include "core/config.hpp"
#include "core/ecs.hpp"
#include "core/metrics.hpp"
#include "core/plugins.hpp"
#include "core/scheduler.hpp"
#include "core/soa.hpp"
#include "core/spatial.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace simu {

constexpr double kPhysicsSize = 60.0;

// 内置 2D 刚体：与 Jolt/Box2D 通过同一 PhysicsBackend 接口替换。
struct RigidBody {
    double inv_mass = 1.0;
    double radius = 1.0;
    double restitution = 0.8;
};

// 内置 SPH/PBF 粒子：密度估计 + 位置约束，演示无网格流体。
struct Particle {
    double mass = 1.0;
    double density = 0.0;
    double pressure = 0.0;
};

inline void initialize_physics(World& world, const ScenarioConfig& cfg, Rng& rng) {
    for (const auto& group : cfg.entities) {
        const bool rigid = std::find(group.archetype.begin(), group.archetype.end(), "RigidBody") != group.archetype.end();
        const bool fluid = std::find(group.archetype.begin(), group.archetype.end(), "Particle") != group.archetype.end();
        for (int i = 0; i < group.count; ++i) {
            const auto e = world.create();
            world.add<Position>(e, Position{rng.range(5.0, kPhysicsSize - 5.0),
                                            rng.range(5.0, kPhysicsSize - 5.0)});
            world.add<Velocity>(e, Velocity{rng.range(-1.5, 1.5), rng.range(-1.5, 1.5)});
            if (rigid) {
                RigidBody body;
                if (const auto* v = group.spawn.find("radius")) body.radius = v->as_double(body.radius);
                if (const auto* v = group.spawn.find("restitution")) body.restitution = v->as_double(body.restitution);
                world.add<RigidBody>(e, body);
            }
            if (fluid) {
                world.add<Particle>(e, Particle{});
            }
        }
    }
}

inline void physics_integrate_system(SystemContext& ctx) {
    struct Pair { Position* position; Velocity* velocity; };
    std::vector<Pair> pairs;
    auto& velocities = ctx.world.storage<Velocity>();
    for (const auto e : velocities.entities()) {
        auto* v = velocities.get(e);
        auto* p = ctx.world.get<Position>(e);
        if (v && p) pairs.push_back(Pair{p, v});
    }
    // SoA 批量积分：job system 存在时按块并行，否则串行。
    parallel_for(pairs.size(), [&](std::size_t i) {
        pairs[i].position->x += pairs[i].velocity->x * ctx.dt;
        pairs[i].position->y += pairs[i].velocity->y * ctx.dt;
    }, ctx.jobs, 64);
}

inline void physics_rigid_system(SystemContext& ctx) {
    auto& bodies = ctx.world.storage<RigidBody>();
    std::vector<Entity> list;
    for (const auto e : bodies.entities()) list.push_back(e);

    // 演示用 O(n²) 宽相；规模上来后替换为空间哈希 + 岛屿并行的求解器。
    for (std::size_t i = 0; i < list.size(); ++i) {
        auto* a = bodies.get(list[i]);
        auto* pa = ctx.world.get<Position>(list[i]);
        auto* va = ctx.world.get<Velocity>(list[i]);
        if (!a || !pa || !va) continue;
        for (std::size_t j = i + 1; j < list.size(); ++j) {
            auto* b = bodies.get(list[j]);
            auto* pb = ctx.world.get<Position>(list[j]);
            auto* vb = ctx.world.get<Velocity>(list[j]);
            if (!b || !pb || !vb) continue;

            const double dx = pb->x - pa->x;
            const double dy = pb->y - pa->y;
            const double distance = std::hypot(dx, dy);
            const double overlap_distance = a->radius + b->radius;
            if (distance >= overlap_distance || distance < 1e-9) continue;

            const double nx = dx / distance;
            const double ny = dy / distance;
            const double relative_normal = (vb->x - va->x) * nx + (vb->y - va->y) * ny;
            const double inv_sum = a->inv_mass + b->inv_mass;
            if (relative_normal < 0.0 && inv_sum > 0.0) {
                const double impulse = -(1.0 + std::min(a->restitution, b->restitution))
                                       * relative_normal / inv_sum;
                va->x -= impulse * a->inv_mass * nx;
                va->y -= impulse * a->inv_mass * ny;
                vb->x += impulse * b->inv_mass * nx;
                vb->y += impulse * b->inv_mass * ny;
            }
            const double correction = (overlap_distance - distance) / inv_sum * 0.8;
            pa->x -= correction * a->inv_mass * nx;
            pa->y -= correction * a->inv_mass * ny;
            pb->x += correction * b->inv_mass * nx;
            pb->y += correction * b->inv_mass * ny;
        }
        const double r = a->radius;
        if (pa->x < r) { pa->x = r; va->x = std::fabs(va->x) * a->restitution; }
        if (pa->x > kPhysicsSize - r) { pa->x = kPhysicsSize - r; va->x = -std::fabs(va->x) * a->restitution; }
        if (pa->y < r) { pa->y = r; va->y = std::fabs(va->y) * a->restitution; }
        if (pa->y > kPhysicsSize - r) { pa->y = kPhysicsSize - r; va->y = -std::fabs(va->y) * a->restitution; }
    }
}

inline void physics_fluid_system(SystemContext& ctx) {
    SpatialHash hash(3.0);
    hash.rebuild(ctx.world);
    auto& particles = ctx.world.storage<Particle>();
    std::vector<Entity> list;
    for (const auto e : particles.entities()) list.push_back(e);

    for (const auto e : list) {
        auto* particle = particles.get(e);
        const auto* p = ctx.world.get<Position>(e);
        if (!particle || !p) continue;
        double density = 0.0;
        for (const auto other : hash.query(p->x, p->y, 3.0)) {
            if (other == e || !ctx.world.has<Particle>(other)) continue;
            const auto* op = ctx.world.get<Position>(other);
            if (!op) continue;
            const double distance = std::hypot(op->x - p->x, op->y - p->y);
            if (distance < 3.0) {
                const double weight = 1.0 - distance / 3.0;
                density += weight * weight;
            }
        }
        particle->density = density;
        particle->pressure = std::max(0.0, density - 2.0) * 0.35;
    }

    // PBF 风格的密度约束投影：过密邻居对互相推开，若干次迭代收敛。
    for (int iteration = 0; iteration < 2; ++iteration) {
        for (std::size_t i = 0; i < list.size(); ++i) {
            auto* pa = ctx.world.get<Position>(list[i]);
            if (!pa) continue;
            for (const auto other : hash.query(pa->x, pa->y, 2.0)) {
                if (other <= list[i] || !ctx.world.has<Particle>(other)) continue;
                auto* pb = ctx.world.get<Position>(other);
                if (!pb) continue;
                const double dx = pb->x - pa->x;
                const double dy = pb->y - pa->y;
                const double distance = std::hypot(dx, dy);
                if (distance >= 1.2 || distance < 1e-9) continue;
                const double push = (1.2 - distance) * 0.12;
                pa->x -= dx / distance * push;
                pa->y -= dy / distance * push;
                pb->x += dx / distance * push;
                pb->y += dy / distance * push;
            }
        }
    }

    for (const auto e : list) {
        auto* p = ctx.world.get<Position>(e);
        auto* v = ctx.world.get<Velocity>(e);
        if (!p || !v) continue;
        if (p->x < 1.0) { p->x = 1.0; v->x = std::fabs(v->x) * 0.5; }
        if (p->x > kPhysicsSize - 1.0) { p->x = kPhysicsSize - 1.0; v->x = -std::fabs(v->x) * 0.5; }
        if (p->y < 1.0) { p->y = 1.0; v->y = std::fabs(v->y) * 0.5; }
        if (p->y > kPhysicsSize - 1.0) { p->y = kPhysicsSize - 1.0; v->y = -std::fabs(v->y) * 0.5; }
    }
}

inline void physics_metrics_system(SystemContext& ctx) {
    const auto interval = std::max(1.0, ctx.config.output.interval.empty()
                                       ? 1.0 : std::stod(ctx.config.output.interval));
    const int interval_steps = std::max(1, static_cast<int>(std::lround(interval / ctx.dt)));
    if (ctx.step % interval_steps != 0) return;

    const auto rigid_count = ctx.world.storage<RigidBody>().size();
    const auto& particles = ctx.world.storage<Particle>();
    double density_sum = 0.0;
    for (const auto e : particles.entities()) {
        if (const auto* p = particles.get(e)) density_sum += p->density;
    }
    ctx.metrics.record(ctx.time, {
        {"bodies", static_cast<double>(rigid_count)},
        {"particles", static_cast<double>(particles.size())},
        {"avg_density", particles.size() ? density_sum / particles.size() : 0.0}
    });
}

inline void register_physics_plugins() {
    auto& registry = PluginRegistry::instance();
    registry.add("physics.integrate", physics_integrate_system);
    registry.add("physics.rigid", physics_rigid_system);
    registry.add("physics.fluid", physics_fluid_system);
    registry.add("physics.metrics", physics_metrics_system);
}

} // namespace simu
