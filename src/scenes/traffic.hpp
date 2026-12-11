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
#include <string>

namespace simu {

constexpr double kStopLine = 50.0;
constexpr double kRoadLength = 100.0;

struct Vehicle {
    double desired_speed = 1.0;
    bool waiting = false;
    double wait_time = 0.0;
};

struct Signal {
    bool green = true;
    int passed = 0;
};

namespace detail {

inline Entity find_signal(World& world) {
    const auto& signals = world.storage<Signal>();
    return signals.entities().empty() ? kNullEntity : signals.entities().front();
}

inline Entity spawn_vehicle(World& world, Rng& rng, double x, double speed, double desired) {
    const auto e = world.create();
    world.add<Position>(e, Position{x, 1.0 + rng.range(-0.05, 0.05)});
    world.add<Velocity>(e, Velocity{speed, 0.0});
    world.add<Vehicle>(e, Vehicle{desired, false, 0.0});
    return e;
}

} // namespace detail

inline void initialize_traffic(World& world, const ScenarioConfig& cfg, Rng& rng, EventQueue& events) {
    const auto signal = world.create();
    world.add<Position>(signal, Position{kStopLine, 0.0});
    world.add<Signal>(signal, Signal{true, 0});
    events.schedule(3.0, 1, "signal_switch", static_cast<int>(signal), 0.0);
    events.schedule(0.5, 2, "spawn_vehicle", 0, 0.0);

    for (const auto& group : cfg.entities) {
        for (int i = 0; i < group.count; ++i) {
            const auto* x_value = group.spawn.find("x");
            const double x = x_value && x_value->is_list()
                ? rng.range(x_value->list[0].as_double(0.0), x_value->list[1].as_double(10.0))
                : 0.0;
            const auto* speed_value = group.spawn.find("speed");
            const double speed = speed_value && speed_value->is_list()
                ? rng.range(speed_value->list[0].as_double(1.0), speed_value->list[1].as_double(1.5))
                : 1.0;
            const auto* desired_value = group.spawn.find("desired");
            const double desired = desired_value && desired_value->is_list()
                ? rng.range(desired_value->list[0].as_double(1.0), desired_value->list[1].as_double(1.4))
                : 1.2;
            detail::spawn_vehicle(world, rng, x, speed, desired);
        }
    }
}

inline void traffic_events_system(SystemContext& ctx) {
    ctx.events.dispatch_up_to(ctx.time, [&](const Event& event) {
        if (event.type == "signal_switch") {
            auto* signal = ctx.world.get<Signal>(static_cast<Entity>(event.entity));
            if (!signal) return;
            signal->green = event.payload > 0.5;
            ctx.events.schedule(event.time + 3.0, 1, "signal_switch", event.entity,
                                signal->green ? 0.0 : 1.0);
        } else if (event.type == "spawn_vehicle") {
            detail::spawn_vehicle(ctx.world, ctx.rng, 0.0,
                                  ctx.rng.range(0.9, 1.3), ctx.rng.range(1.0, 1.4));
            ctx.events.schedule(event.time + 0.6, 2, "spawn_vehicle");
        }
    });
}

inline void traffic_follow_system(SystemContext& ctx) {
    std::vector<Entity> cars;
    auto& vehicles = ctx.world.storage<Vehicle>();
    for (const auto e : vehicles.entities()) cars.push_back(e);
    std::sort(cars.begin(), cars.end(), [&](Entity a, Entity b) {
        const auto* pa = ctx.world.get<Position>(a);
        const auto* pb = ctx.world.get<Position>(b);
        return pa && pb && pa->x < pb->x;
    });

    const auto signal_entity = detail::find_signal(ctx.world);
    const auto* signal = signal_entity ? ctx.world.get<Signal>(signal_entity) : nullptr;
    const bool green = signal ? signal->green : true;

    for (std::size_t i = 0; i < cars.size(); ++i) {
        const auto e = cars[i];
        auto* vehicle = vehicles.get(e);
        auto* position = ctx.world.get<Position>(e);
        auto* velocity = ctx.world.get<Velocity>(e);
        if (!vehicle || !position || !velocity) continue;

        double target = vehicle->desired_speed;
        if (i + 1 < cars.size()) {
            const auto* front = ctx.world.get<Position>(cars[i + 1]);
            if (front) {
                const double gap = front->x - position->x - 2.0;
                const double safe = velocity->x + 2.0;
                if (gap < safe) target = std::min(target, std::max(0.0, (gap - 1.0) * 0.9));
            }
        }
        if (!green && position->x < kStopLine) {
            const double gap = kStopLine - position->x - 1.0;
            const double safe = velocity->x + 3.0;
            if (gap < safe) target = std::min(target, std::max(0.0, (gap - 0.5) * 0.9));
        }

        velocity->x += (target - velocity->x) * std::min(1.0, ctx.dt * 2.5);
        velocity->x = std::max(0.0, velocity->x);
        vehicle->waiting = velocity->x < 0.05;
        if (vehicle->waiting) vehicle->wait_time += ctx.dt;
    }
}

inline void traffic_move_system(SystemContext& ctx) {
    std::vector<Entity> gone;
    int crossed = 0;
    auto& positions = ctx.world.storage<Position>();
    for (const auto e : positions.entities()) {
        auto* p = positions.get(e);
        auto* v = ctx.world.get<Velocity>(e);
        if (!p || !v || !ctx.world.has<Vehicle>(e)) continue;
        const double previous_x = p->x;
        p->x += v->x * ctx.dt;
        if (previous_x < kStopLine && p->x >= kStopLine) ++crossed;
        if (p->x > kRoadLength) gone.push_back(e);
    }
    if (crossed > 0) {
        const auto signal = detail::find_signal(ctx.world);
        if (auto* s = signal ? ctx.world.get<Signal>(signal) : nullptr) {
            s->passed += crossed;
        }
    }
    for (const auto e : gone) ctx.world.destroy(e);
}

inline void traffic_metrics_system(SystemContext& ctx) {
    const auto interval = std::max(1.0, ctx.config.output.interval.empty()
                                       ? 1.0 : std::stod(ctx.config.output.interval));
    const int interval_steps = std::max(1, static_cast<int>(std::lround(interval / ctx.dt)));
    if (ctx.step % interval_steps != 0) return;

    int active = 0;
    int waiting = 0;
    double total_wait = 0.0;
    auto& vehicles = ctx.world.storage<Vehicle>();
    for (const auto e : vehicles.entities()) {
        const auto* vehicle = vehicles.get(e);
        if (!vehicle) continue;
        ++active;
        if (vehicle->waiting) ++waiting;
        total_wait += vehicle->wait_time;
    }
    const auto signal = detail::find_signal(ctx.world);
    const auto* s = signal ? ctx.world.get<Signal>(signal) : nullptr;
    ctx.metrics.record(ctx.time, {
        {"active", static_cast<double>(active)},
        {"waiting", static_cast<double>(waiting)},
        {"avg_wait", active ? total_wait / active : 0.0},
        {"passed", static_cast<double>(s ? s->passed : 0)}
    });
}

inline void register_traffic_plugins() {
    auto& registry = PluginRegistry::instance();
    registry.add("traffic.events", traffic_events_system);
    registry.add("traffic.follow", traffic_follow_system);
    registry.add("traffic.move", traffic_move_system);
    registry.add("traffic.metrics", traffic_metrics_system);
}

} // namespace simu
