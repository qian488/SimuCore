#pragma once

#include "core/components.hpp"
#include "core/distributed.hpp"
#include "core/ecs.hpp"
#include "core/events.hpp"
#include "scenes/physics.hpp"
#include "scenes/traffic.hpp"

#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace simu {

struct Snapshot {
    int step = 0;
    std::string rng_state;
    std::vector<Event> events;
    // 按 dense 顺序保存，恢复后系统遍历顺序与随机数消耗顺序才能保持一致。
    std::vector<std::pair<Entity, std::string>> positions;
    std::vector<std::pair<Entity, std::string>> velocities;
    std::vector<std::pair<Entity, std::string>> species;
    std::vector<std::pair<Entity, std::string>> vehicles;
    std::vector<std::pair<Entity, std::string>> signals;
    std::vector<std::pair<Entity, std::string>> bodies;
    std::vector<std::pair<Entity, std::string>> particles;
    std::vector<std::pair<Entity, std::string>> owners;
    std::vector<std::pair<Entity, std::string>> authorities;
};

namespace detail {

template <typename... Values>
std::string record_line(Entity e, Values... values) {
    std::ostringstream out;
    out << std::setprecision(17) << e;
    ((out << ' ' << values), ...);
    return out.str();
}

inline std::string record_line(Entity e, const Position& v) { return record_line(e, v.x, v.y); }
inline std::string record_line(Entity e, const Velocity& v) { return record_line(e, v.x, v.y); }
inline std::string record_line(Entity e, const Species& v) { return record_line(e, v.kind, v.energy); }
inline std::string record_line(Entity e, const Vehicle& v) {
    return record_line(e, v.desired_speed, v.waiting ? 1 : 0, v.wait_time);
}
inline std::string record_line(Entity e, const Signal& v) {
    return record_line(e, v.green ? 1 : 0, v.passed);
}
inline std::string record_line(Entity e, const RigidBody& v) {
    return record_line(e, v.inv_mass, v.radius, v.restitution);
}
inline std::string record_line(Entity e, const Particle& v) {
    return record_line(e, v.mass, v.density, v.pressure);
}
inline std::string record_line(Entity e, const Ownership& v) { return record_line(e, v.node); }
inline std::string record_line(Entity e, const AuthorityState& v) { return record_line(e, v.transfers); }

template <typename T>
void capture_storage(const ComponentStorage<T>& storage,
                     std::vector<std::pair<Entity, std::string>>& target) {
    for (std::size_t i = 0; i < storage.entities().size(); ++i) {
        target.emplace_back(storage.entities()[i],
                            record_line(storage.entities()[i], storage.values()[i]));
    }
}

inline void write_section(std::ostream& out, const std::string& name,
                          const std::vector<std::pair<Entity, std::string>>& section) {
    out << "[" << name << "]\n";
    for (const auto& pair : section) out << pair.second << '\n';
}

} // namespace detail

inline Snapshot capture(const World& world, int step, const Rng& rng, EventQueue& events) {
    Snapshot snapshot;
    snapshot.step = step;
    snapshot.rng_state = rng.state();
    snapshot.events = events.drain();
    events.restore(snapshot.events);

    if (world.has_storage<Position>()) detail::capture_storage(world.storage<Position>(), snapshot.positions);
    if (world.has_storage<Velocity>()) detail::capture_storage(world.storage<Velocity>(), snapshot.velocities);
    if (world.has_storage<Species>()) detail::capture_storage(world.storage<Species>(), snapshot.species);
    if (world.has_storage<Vehicle>()) detail::capture_storage(world.storage<Vehicle>(), snapshot.vehicles);
    if (world.has_storage<Signal>()) detail::capture_storage(world.storage<Signal>(), snapshot.signals);
    if (world.has_storage<RigidBody>()) detail::capture_storage(world.storage<RigidBody>(), snapshot.bodies);
    if (world.has_storage<Particle>()) detail::capture_storage(world.storage<Particle>(), snapshot.particles);
    if (world.has_storage<Ownership>()) detail::capture_storage(world.storage<Ownership>(), snapshot.owners);
    if (world.has_storage<AuthorityState>()) detail::capture_storage(world.storage<AuthorityState>(), snapshot.authorities);
    return snapshot;
}

inline void restore(World& world, const Snapshot& snapshot, Rng& rng, EventQueue& events) {
    world.clear();
    rng.set_state(snapshot.rng_state);
    events.restore(snapshot.events);

    std::set<Entity> ids;
    for (const auto* section : {&snapshot.positions, &snapshot.velocities, &snapshot.species,
                                &snapshot.vehicles, &snapshot.signals, &snapshot.bodies,
                                &snapshot.particles, &snapshot.owners, &snapshot.authorities}) {
        for (const auto& pair : *section) ids.insert(pair.first);
    }
    for (const auto e : ids) world.create_with_id(e);

    for (const auto& pair : snapshot.positions) {
        Entity e; Position value;
        std::istringstream in(pair.second);
        in >> e >> value.x >> value.y;
        world.add<Position>(e, value);
    }
    for (const auto& pair : snapshot.velocities) {
        Entity e; Velocity value;
        std::istringstream in(pair.second);
        in >> e >> value.x >> value.y;
        world.add<Velocity>(e, value);
    }
    for (const auto& pair : snapshot.species) {
        Entity e; Species value;
        std::istringstream in(pair.second);
        in >> e >> value.kind >> value.energy;
        world.add<Species>(e, value);
    }
    for (const auto& pair : snapshot.vehicles) {
        Entity e; Vehicle value;
        std::istringstream in(pair.second);
        in >> e >> value.desired_speed >> value.waiting >> value.wait_time;
        world.add<Vehicle>(e, value);
    }
    for (const auto& pair : snapshot.signals) {
        Entity e; Signal value;
        std::istringstream in(pair.second);
        in >> e >> value.green >> value.passed;
        world.add<Signal>(e, value);
    }
    for (const auto& pair : snapshot.bodies) {
        Entity e; RigidBody value;
        std::istringstream in(pair.second);
        in >> e >> value.inv_mass >> value.radius >> value.restitution;
        world.add<RigidBody>(e, value);
    }
    for (const auto& pair : snapshot.particles) {
        Entity e; Particle value;
        std::istringstream in(pair.second);
        in >> e >> value.mass >> value.density >> value.pressure;
        world.add<Particle>(e, value);
    }
    for (const auto& pair : snapshot.owners) {
        Entity e; Ownership value;
        std::istringstream in(pair.second);
        in >> e >> value.node;
        world.add<Ownership>(e, value);
    }
    for (const auto& pair : snapshot.authorities) {
        Entity e; AuthorityState value;
        std::istringstream in(pair.second);
        in >> e >> value.transfers;
        world.add<AuthorityState>(e, value);
    }
}

inline void write_snapshot(const std::string& path, const Snapshot& snapshot) {
    std::ofstream out(path);
    out << std::setprecision(17);
    out << "step " << snapshot.step << '\n';
    out << "rng " << snapshot.rng_state << '\n';
    out << "[events]\n";
    for (const auto& event : snapshot.events) {
        out << event.time << ' ' << event.priority << ' ' << event.sequence << ' '
            << event.type << ' ' << event.entity << ' ' << event.payload << '\n';
    }
    detail::write_section(out, "positions", snapshot.positions);
    detail::write_section(out, "velocities", snapshot.velocities);
    detail::write_section(out, "species", snapshot.species);
    detail::write_section(out, "vehicles", snapshot.vehicles);
    detail::write_section(out, "signals", snapshot.signals);
    detail::write_section(out, "bodies", snapshot.bodies);
    detail::write_section(out, "particles", snapshot.particles);
    detail::write_section(out, "owners", snapshot.owners);
    detail::write_section(out, "authorities", snapshot.authorities);
}

inline Snapshot read_snapshot(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open snapshot: " + path);
    Snapshot snapshot;
    std::string key;
    in >> key >> snapshot.step;
    in >> key;
    std::getline(in, snapshot.rng_state);
    if (!snapshot.rng_state.empty()) snapshot.rng_state.erase(0, 1);

    std::string line;
    std::string section;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        if (line.front() == '[') {
            section = line.substr(1, line.find(']') - 1);
            continue;
        }
        std::vector<std::pair<Entity, std::string>>* target = nullptr;
        if (section == "events") {
            Event event;
            std::istringstream row(line);
            row >> event.time >> event.priority >> event.sequence >> event.type
                >> event.entity >> event.payload;
            snapshot.events.push_back(event);
            continue;
        } else if (section == "positions") target = &snapshot.positions;
        else if (section == "velocities") target = &snapshot.velocities;
        else if (section == "species") target = &snapshot.species;
        else if (section == "vehicles") target = &snapshot.vehicles;
        else if (section == "signals") target = &snapshot.signals;
        else if (section == "bodies") target = &snapshot.bodies;
        else if (section == "particles") target = &snapshot.particles;
        else if (section == "owners") target = &snapshot.owners;
        else if (section == "authorities") target = &snapshot.authorities;
        if (target) {
            Entity e = 0;
            std::istringstream row(line);
            row >> e;
            target->emplace_back(e, line);
        }
    }
    return snapshot;
}

} // namespace simu
