#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace simu {

// 离散事件：时间 -> 优先级 -> 递增序号，保证同一时刻的事件处理顺序完全确定。
struct Event {
    double time = 0.0;
    std::uint64_t priority = 0;
    std::uint64_t sequence = 0;
    std::string type;
    int entity = 0;
    double payload = 0.0;
};

struct EventCompare {
    bool operator()(const Event& a, const Event& b) const {
        if (a.time != b.time) return a.time > b.time;
        if (a.priority != b.priority) return a.priority > b.priority;
        return a.sequence > b.sequence;
    }
};

using EventHandler = std::function<void(const Event&)>;

class EventQueue {
public:
    void schedule(double time, std::uint64_t priority, std::string type,
                  int entity = 0, double payload = 0.0) {
        Event event;
        event.time = time;
        event.priority = priority;
        event.sequence = next_sequence_++;
        event.type = std::move(type);
        event.entity = entity;
        event.payload = payload;
        heap_.push(std::move(event));
    }

    bool empty() const { return heap_.empty(); }
    std::size_t size() const { return heap_.size(); }

    double next_time() const {
        return heap_.empty() ? 0.0 : heap_.top().time;
    }

    const Event& peek() const {
        if (heap_.empty()) throw std::runtime_error("event queue is empty");
        return heap_.top();
    }

    Event pop() {
        if (heap_.empty()) throw std::runtime_error("event queue is empty");
        Event event = heap_.top();
        heap_.pop();
        return event;
    }

    // 处理所有不晚于 now 的事件；handler 可以再调度新事件。
    std::size_t dispatch_up_to(double now, const EventHandler& handler) {
        std::size_t count = 0;
        while (!heap_.empty() && heap_.top().time <= now + 1e-12) {
            const auto event = pop();
            handler(event);
            ++count;
        }
        return count;
    }

    void clear() {
        while (!heap_.empty()) heap_.pop();
        next_sequence_ = 0;
    }

    std::vector<Event> drain() {
        std::vector<Event> out;
        while (!heap_.empty()) {
            out.push_back(heap_.top());
            heap_.pop();
        }
        return out;
    }

    void restore(const std::vector<Event>& events) {
        clear();
        for (const auto& event : events) {
            heap_.push(event);
            next_sequence_ = std::max(next_sequence_, event.sequence + 1);
        }
    }

private:
    std::priority_queue<Event, std::vector<Event>, EventCompare> heap_;
    std::uint64_t next_sequence_ = 0;
};

} // namespace simu
