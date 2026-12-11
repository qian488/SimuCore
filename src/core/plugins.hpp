#pragma once

#include "core/scheduler.hpp"

#include <map>
#include <stdexcept>
#include <string>
#include <utility>

namespace simu {

// 全局插件注册表：场景在 register_*_plugins() 中登记系统，引擎按配置中的
// plugin 名称解析。新增求解器不需要改动引擎与调度器。
class PluginRegistry {
public:
    static PluginRegistry& instance() {
        static PluginRegistry registry;
        return registry;
    }

    void add(const std::string& name, SystemFn fn) {
        registry_[name] = std::move(fn);
    }

    bool contains(const std::string& name) const {
        return registry_.find(name) != registry_.end();
    }

    SystemFn get(const std::string& name) const {
        const auto it = registry_.find(name);
        if (it == registry_.end()) throw std::runtime_error("unknown plugin: " + name);
        return it->second;
    }

private:
    std::map<std::string, SystemFn> registry_;
};

} // namespace simu
