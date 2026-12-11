#pragma once

#include "core/jobs.hpp"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <future>
#include <utility>
#include <vector>

namespace simu {

// 在连续数组上按块并行处理；grain 控制任务粒度。
// deterministic 模式仍可安全使用：每个元素的更新互不依赖。
template <typename Fn>
void parallel_for(std::size_t count, Fn&& fn, JobSystem* jobs = nullptr, std::size_t grain = 256) {
    if (count == 0) return;
    if (!jobs || count <= grain) {
        for (std::size_t i = 0; i < count; ++i) fn(i);
        return;
    }
    std::vector<std::future<void>> futures;
    for (std::size_t begin = 0; begin < count; begin += grain) {
        const auto end = std::min(begin + grain, count);
        futures.push_back(jobs->submit([&fn, begin, end] {
            for (std::size_t i = begin; i < end; ++i) fn(i);
        }));
    }
    for (auto& future : futures) future.get();
}

} // namespace simu
