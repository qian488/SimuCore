#pragma once

#include "core/components.hpp"
#include "core/config.hpp"
#include "core/ecs.hpp"
#include "core/expression.hpp"
#include "core/lod.hpp"
#include "core/metrics.hpp"
#include "core/plugins.hpp"
#include "core/scheduler.hpp"
#include "core/spatial.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace simu {

constexpr double kPi = 3.14159265358979323846;

namespace detail {

inline bool has_component(const EntityGroup& group, const std::string& name) {
    return std::find(group.archetype.begin(), group.archetype.end(), name) != group.archetype.end();
}

inline double spawn_number(const Value& spawn, const std::string& key, double fallback, Rng& rng) {
    const auto* value = spawn.find(key);
    if (!value) return fallback;
    if (value->is_list() && value->list.size() >= 2) {
        return rng.range(value->list[0].as_double(fallback), value->list[1].as_double(fallback));
    }
    return value->as_double(fallback);
}

inline void bounce(double& position, double& velocity) {
    if (position < 0.0) {
        position = 0.0;
        velocity = -velocity;
    } else if (position > kWorldSize) {
        position = kWorldSize;
        velocity = -velocity;
    }
}

} // namespace detail

inline void initialize_scene(World& world, const ScenarioConfig& cfg, Rng& rng) {
    for (const auto& group : cfg.entities) {
        const bool with_position = detail::has_component(group, "Position");
        const bool with_velocity = detail::has_component(group, "Velocity");
        const bool with_species = detail::has_component(group, "Species");
        const bool with_lod = detail::has_component(group, "Lod");

        const auto* kind_value = group.spawn.find("kind");
        const int kind = kind_value ? kind_value->as_int(0) : 0;
        for (int i = 0; i < group.count; ++i) {
            const auto e = world.create();
            const double energy = detail::spawn_number(group.spawn, "energy", 10.0, rng);
            const double speed = detail::spawn_number(group.spawn, "speed", 0.0, rng);
            if (with_position) {
                world.add<Position>(e, Position{rng.range(0.0, kWorldSize), rng.range(0.0, kWorldSize)});
            }
            if (with_velocity) {
                const auto angle = rng.range(0.0, kPi * 2.0);
                world.add<Velocity>(e, Velocity{std::cos(angle) * speed, std::sin(angle) * speed});
            }
            if (with_species) {
                world.add<Species>(e, Species{kind, energy});
            }
            if (with_lod) {
                world.add<Lod>(e, Lod{0});
            }
        }
    }
}

inline void integrate_system(SystemContext& ctx) {
    auto& positions = ctx.world.storage<Position>();
    auto& velocities = ctx.world.storage<Velocity>();
    for (const auto e : positions.entities()) {
        auto* p = positions.get(e);
        auto* v = velocities.get(e);
        if (!p || !v || lod_level_of(ctx.world, e) >= 2) continue;
        p->x += v->x * ctx.dt;
        p->y += v->y * ctx.dt;
        detail::bounce(p->x, v->x);
        detail::bounce(p->y, v->y);
    }
}

inline void forage_system(SystemContext& ctx) {
    SpatialHash hash(4.0);
    hash.rebuild(ctx.world);
    std::vector<Entity> consumed;
    auto& species = ctx.world.storage<Species>();
    for (const auto e : species.entities()) {
        auto* rabbit = species.get(e);
        if (!rabbit || rabbit->kind != 1 || lod_level_of(ctx.world, e) >= 2) continue;
        const auto* p = ctx.world.get<Position>(e);
        if (!p) continue;
        for (const auto other : hash.query(p->x, p->y, 2.0)) {
            const auto* grass = ctx.world.get<Species>(other);
            if (!grass || grass->kind != 0) continue;
            rabbit->energy += 12.0;
            consumed.push_back(other);
            break;
        }
    }
    std::sort(consumed.begin(), consumed.end());
    consumed.erase(std::unique(consumed.begin(), consumed.end()), consumed.end());
    for (const auto e : consumed) ctx.world.destroy(e);
}

inline void predation_system(SystemContext& ctx) {
    SpatialHash hash(4.0);
    hash.rebuild(ctx.world);
    std::vector<Entity> consumed;
    auto& species = ctx.world.storage<Species>();
    for (const auto e : species.entities()) {
        auto* fox = species.get(e);
        if (!fox || fox->kind != 2 || lod_level_of(ctx.world, e) >= 2) continue;
        const auto* p = ctx.world.get<Position>(e);
        if (!p) continue;
        for (const auto other : hash.query(p->x, p->y, 2.5)) {
            const auto* rabbit = ctx.world.get<Species>(other);
            if (!rabbit || rabbit->kind != 1) continue;
            fox->energy += 18.0;
            consumed.push_back(other);
            break;
        }
    }
    std::sort(consumed.begin(), consumed.end());
    consumed.erase(std::unique(consumed.begin(), consumed.end()), consumed.end());
    for (const auto e : consumed) ctx.world.destroy(e);
}

inline void metabolism_system(SystemContext& ctx) {
    std::vector<Entity> dead;
    auto& species = ctx.world.storage<Species>();
    for (const auto e : species.entities()) {
        auto* s = species.get(e);
        if (!s || s->kind == 0) continue;
        const int level = lod_level_of(ctx.world, e);
        if (level >= 2) continue;
        const double rate = (s->kind == 2 ? 2.5 : 2.0) * (level == 1 ? 0.5 : 1.0);
        s->energy -= rate * ctx.dt;
        if (s->energy <= 0.0) dead.push_back(e);
    }
    for (const auto e : dead) ctx.world.destroy(e);
}

inline void reproduce_system(SystemContext& ctx) {
    struct Birth {
        int kind;
        double x;
        double y;
        double vx;
        double vy;
    };
    std::vector<Birth> births;
    auto& species = ctx.world.storage<Species>();

    for (const auto& rule : ctx.config.rules) {
        std::vector<Entity> matched;
        for (const auto e : species.entities()) {
            const auto* s = species.get(e);
            if (!s || s->kind == 0 || lod_level_of(ctx.world, e) >= 2) continue;
            if (eval_rule(ctx.world, e, rule.when)) matched.push_back(e);
        }

        const auto* spawn_value = rule.then.find("spawn");
        const auto* cost_value = rule.then.find("cost");
        const int spawn_count = spawn_value ? spawn_value->as_int(0) : 0;
        const double energy_cost = cost_value ? cost_value->as_double(0.0) : 0.0;
        if (spawn_count <= 0) continue;

        for (const auto e : matched) {
            auto* s = species.get(e);
            if (!s || s->energy <= energy_cost) continue;
            s->energy -= energy_cost;
            const auto* p = ctx.world.get<Position>(e);
            const auto* v = ctx.world.get<Velocity>(e);
            for (int i = 0; i < spawn_count; ++i) {
                const auto angle = ctx.rng.range(0.0, kPi * 2.0);
                births.push_back(Birth{
                    s->kind,
                    p ? p->x + 0.5 : 0.0,
                    p ? p->y + 0.5 : 0.0,
                    v ? v->x * 0.8 + std::cos(angle) * 0.5 : 0.0,
                    v ? v->y * 0.8 + std::sin(angle) * 0.5 : 0.0
                });
            }
        }
    }

    for (const auto& birth : births) {
        const auto e = ctx.world.create();
        ctx.world.add<Position>(e, Position{birth.x, birth.y});
        ctx.world.add<Velocity>(e, Velocity{birth.vx, birth.vy});
        ctx.world.add<Species>(e, Species{birth.kind, 30.0});
    }
}

inline void regrow_system(SystemContext& ctx) {
    auto& species = ctx.world.storage<Species>();
    int grass = 0;
    for (const auto e : species.entities()) {
        const auto* s = species.get(e);
        if (s && s->kind == 0) ++grass;
    }
    if (grass >= 900 || ctx.rng.uniform() > 0.5) return;
    const auto e = ctx.world.create();
    ctx.world.add<Position>(e, Position{ctx.rng.range(0.0, kWorldSize), ctx.rng.range(0.0, kWorldSize)});
    ctx.world.add<Species>(e, Species{0, 10.0});
}

inline void metrics_system(SystemContext& ctx) {
    const auto interval = std::max(1.0, ctx.config.output.interval.empty()
                                       ? 1.0 : std::stod(ctx.config.output.interval));
    const int interval_steps = std::max(1, static_cast<int>(std::lround(interval / ctx.dt)));
    if (ctx.step % interval_steps != 0) return;

    int grass = 0;
    int rabbit = 0;
    int fox = 0;
    double total_energy = 0.0;
    int animal_count = 0;
    auto& species = ctx.world.storage<Species>();
    for (const auto e : species.entities()) {
        const auto* s = species.get(e);
        if (!s) continue;
        switch (s->kind) {
            case 0: ++grass; break;
            case 1: ++rabbit; break;
            case 2: ++fox; break;
            default: break;
        }
        if (s->kind != 0) {
            total_energy += s->energy;
            ++animal_count;
        }
    }
    ctx.metrics.record(ctx.time, {
        {"grass", static_cast<double>(grass)},
        {"rabbit", static_cast<double>(rabbit)},
        {"fox", static_cast<double>(fox)},
        {"avg_energy", animal_count ? total_energy / animal_count : 0.0}
    });
}

// 场景插件登记：引擎构建时统一调用，配置中的 plugin 字段按名称解析。
inline void register_ecology_plugins() {
    auto& registry = PluginRegistry::instance();
    registry.add("builtin.integrate", integrate_system);
    registry.add("eco.forage", forage_system);
    registry.add("eco.predation", predation_system);
    registry.add("eco.metabolism", metabolism_system);
    registry.add("eco.reproduce", reproduce_system);
    registry.add("eco.regrow", regrow_system);
    registry.add("builtin.metrics", metrics_system);
    register_lod_plugins();
}

inline SystemFn resolve_plugin(const std::string& name) {
    return PluginRegistry::instance().get(name);
}

} // namespace simu
