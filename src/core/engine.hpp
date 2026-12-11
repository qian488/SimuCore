#pragma once

#include "core/config.hpp"
#include "core/ecs.hpp"
#include "core/distributed.hpp"
#include "core/events.hpp"
#include "core/hybrid.hpp"
#include "core/jobs.hpp"
#include "core/metrics.hpp"
#include "core/plugins.hpp"
#include "core/scheduler.hpp"
#include "core/snapshot.hpp"
#include "scenes/ecology.hpp"
#include "scenes/physics.hpp"
#include "scenes/traffic.hpp"

#include <string>
#include <utility>

namespace simu {

// 引擎装配层：配置 -> 世界初始化 -> 系统注册 -> 固定步长推进 -> 指标输出。
class Engine {
public:
    explicit Engine(ScenarioConfig cfg)
        : cfg_(std::move(cfg)), rng_(cfg_.world.seed) {}

    void build() {
        register_ecology_plugins();
        register_traffic_plugins();
        register_physics_plugins();
        register_distributed_plugins();

        if (cfg_.scenario == "traffic") {
            initialize_traffic(world_, cfg_, rng_, events_);
        } else if (cfg_.scenario == "physics") {
            initialize_physics(world_, cfg_, rng_);
        } else if (cfg_.scenario == "distributed") {
            initialize_distributed(world_, cfg_, rng_);
        } else {
            initialize_scene(world_, cfg_, rng_);
        }

        for (const auto& system : cfg_.systems) {
            scheduler_.add(SystemDesc{
                system.id,
                system.reads,
                system.writes,
                PluginRegistry::instance().get(system.plugin)
            });
        }
        scheduler_.set_seed(cfg_.world.seed);
        scheduler_.set_deterministic(cfg_.world.deterministic);
        scheduler_.set_job_system(&jobs_);
        scheduler_.prepare();
    }

    void run(int steps, const std::string& output_csv) {
        if (steps <= 0) steps = 1;
        const double dt = cfg_.world.dt;
        const bool mixed = cfg_.world.time == "mixed" || cfg_.world.time == "des";
        HybridClock clock;
        double sim_time = step_offset_ * dt;
        for (int step = 0; step < steps; ++step) {
            const int global_step = step_offset_ + step;
            double step_dt = dt;
            if (mixed && !events_.empty()) {
                const auto decision = clock.decide(sim_time, dt, events_.next_time(), 1.0);
                step_dt = decision.dt;
            }
            SystemContext ctx{world_, rng_, events_, step_dt, sim_time, global_step,
                              metrics_, cfg_, &jobs_};
            scheduler_.run(ctx);
            sim_time += step_dt;
        }
        executed_steps_ = steps;
        metrics_.write_csv(output_csv);
    }

    void save_snapshot(const std::string& path) {
        write_snapshot(path, capture(world_, step_offset_ + executed_steps_, rng_, events_));
    }

    void load_snapshot(const std::string& path) {
        const auto snapshot = read_snapshot(path);
        restore(world_, snapshot, rng_, events_);
        step_offset_ = snapshot.step;
        executed_steps_ = 0;
        metrics_.clear();
    }

    const Metrics& metrics() const { return metrics_; }
    const Scheduler& scheduler() const { return scheduler_; }
    const World& world() const { return world_; }
    const ScenarioConfig& config() const { return cfg_; }
    EventQueue& events() { return events_; }
    JobSystem& jobs() { return jobs_; }

private:
    ScenarioConfig cfg_;
    World world_;
    Rng rng_;
    EventQueue events_;
    Metrics metrics_;
    Scheduler scheduler_;
    JobSystem jobs_;
    int step_offset_ = 0;
    int executed_steps_ = 0;
};

} // namespace simu
