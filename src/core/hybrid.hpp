#pragma once

#include <algorithm>

namespace simu {

// 混合时间推进：默认固定步长；事件稀疏且下一事件不远时，把步子跨到事件时刻，
// 跳过中间空白帧。max_jump 限制单次跳转，避免牺牲过多精度。
class HybridClock {
public:
    struct Decision {
        double dt;
        bool jumped;
    };

    Decision decide(double now, double fixed_dt, double next_event, double max_jump) const {
        if (next_event <= now + fixed_dt) return {fixed_dt, false};
        const double jump = next_event - now;
        if (jump <= max_jump) return {jump, true};
        return {fixed_dt, false};
    }
};

} // namespace simu
