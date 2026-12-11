#pragma once

#include "core/ecs.hpp"
#include "core/jobs.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <string>
#include <utility>
#include <vector>

namespace simu {

struct Metrics;
struct ScenarioConfig;
class EventQueue;

struct SystemContext {
    World& world;
    Rng& rng;
    EventQueue& events;
    double dt;
    double time;
    int step;
    Metrics& metrics;
    const ScenarioConfig& config;
    JobSystem* jobs = nullptr;
};

using SystemFn = std::function<void(SystemContext&)>;

struct SystemDesc {
    std::string id;
    std::vector<std::string> reads;
    std::vector<std::string> writes;
    SystemFn fn;
};

// 根据 reads/writes 声明构造系统 DAG，冲突系统分层、不相交系统同层。
// 当前阶段同层按注册顺序串行执行；job system 接口留在 execute_layer 处。
class Scheduler {
public:
    void add(SystemDesc desc) {
        systems_.push_back(std::move(desc));
        layers_.clear();
    }

    void set_deterministic(bool value) { deterministic_ = value; }
    void set_job_system(JobSystem* jobs) { jobs_ = jobs; }
    void set_seed(std::uint32_t seed) { seed_ = seed; }
    bool deterministic() const { return deterministic_; }

    void prepare() {
        if (systems_.empty()) {
            layers_.clear();
            return;
        }
        if (layers_.empty()) build_layers();
        rng_pool_.clear();
        for (std::size_t i = 0; i < systems_.size(); ++i) {
            rng_pool_.emplace_back(seed_ ^ static_cast<std::uint32_t>(i * 2654435761u));
        }
    }

    void run(SystemContext& ctx) {
        prepare();
        for (const auto& layer : layers_) {
            execute_layer(layer, ctx);
        }
    }

    const std::vector<std::vector<std::size_t>>& layers() const { return layers_; }
    const std::vector<SystemDesc>& systems() const { return systems_; }

private:
    static bool intersects(const std::vector<std::string>& a, const std::vector<std::string>& b) {
        for (const auto& x : a) {
            for (const auto& y : b) {
                if (x == y) return true;
            }
        }
        return false;
    }

    static bool conflicts(const SystemDesc& earlier, const SystemDesc& later) {
        return intersects(earlier.writes, later.reads) ||
               intersects(earlier.writes, later.writes) ||
               intersects(later.writes, earlier.reads);
    }

    void build_layers() {
        if (systems_.empty()) {
            layers_.clear();
            return;
        }
        const auto count = systems_.size();
        std::vector<int> depth(count, 0);
        for (std::size_t i = 0; i < count; ++i) {
            for (std::size_t j = 0; j < i; ++j) {
                if (conflicts(systems_[j], systems_[i])) {
                    depth[i] = std::max(depth[i], depth[j] + 1);
                }
            }
        }
        const auto max_depth = *std::max_element(depth.begin(), depth.end());
        layers_.assign(static_cast<std::size_t>(max_depth) + 1, {});
        for (std::size_t i = 0; i < count; ++i) {
            layers_[static_cast<std::size_t>(depth[i])].push_back(i);
        }
    }

    void execute_layer(const std::vector<std::size_t>& layer, SystemContext& ctx) {
        if (deterministic_ || jobs_ == nullptr || layer.size() <= 1) {
            for (const auto index : layer) systems_[index].fn(ctx);
            return;
        }
        std::vector<std::future<void>> futures;
        futures.reserve(layer.size());
        for (const auto index : layer) {
            futures.push_back(jobs_->submit([this, index, &ctx] {
                SystemContext local{ctx.world, rng_pool_[index], ctx.events, ctx.dt,
                                    ctx.time, ctx.step, ctx.metrics, ctx.config, ctx.jobs};
                systems_[index].fn(local);
            }));
        }
        for (auto& future : futures) future.get();
    }

    std::vector<SystemDesc> systems_;
    std::vector<std::vector<std::size_t>> layers_;
    std::vector<Rng> rng_pool_;
    bool deterministic_ = true;
    JobSystem* jobs_ = nullptr;
    std::uint32_t seed_ = 1;
};

} // namespace simu
