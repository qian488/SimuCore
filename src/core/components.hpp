#pragma once

namespace simu {

constexpr double kWorldSize = 100.0;

// 示例场景的组件集合。真实引擎中这些由配置动态生成，
// 这里显式定义是为了让阶段 1 的内核保持零依赖且类型安全。
struct Position {
    double x = 0.0;
    double y = 0.0;
};

struct Velocity {
    double x = 0.0;
    double y = 0.0;
};

// kind: 0 = 草, 1 = 兔, 2 = 狐
struct Species {
    int kind = 0;
    double energy = 0.0;
};

} // namespace simu
