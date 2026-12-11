#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <utility>
#include <vector>

namespace simu {

using Entity = std::uint32_t;
inline constexpr Entity kNullEntity = 0;

// 类型擦除的存储基类，便于 World::destroy 一次性清除该实体的所有组件。
struct IStorage {
    virtual ~IStorage() = default;
    virtual void remove(Entity e) = 0;
    virtual std::size_t size() const = 0;
};

// 稀疏集 ECS：sparse[entity] -> dense 下标 + 1，删除用 swap-remove，O(1)。
template <typename T>
class ComponentStorage final : public IStorage {
public:
    explicit ComponentStorage(std::size_t initial = 256) {
        sparse_.resize(initial, kNullEntity);
    }

    bool has(Entity e) const noexcept {
        return e < sparse_.size() && sparse_[e] != kNullEntity;
    }

    T& add(Entity e, T value) {
        if (e >= sparse_.size()) {
            sparse_.resize(e + 1, kNullEntity);
        }
        if (has(e)) {
            const auto idx = sparse_[e] - 1;
            data_[idx] = std::move(value);
            return data_[idx];
        }
        sparse_[e] = static_cast<Entity>(dense_.size() + 1);
        dense_.push_back(e);
        data_.push_back(std::move(value));
        return data_.back();
    }

    T* get(Entity e) noexcept {
        return has(e) ? &data_[sparse_[e] - 1] : nullptr;
    }

    const T* get(Entity e) const noexcept {
        return has(e) ? &data_[sparse_[e] - 1] : nullptr;
    }

    void remove(Entity e) override {
        if (!has(e)) return;
        const auto idx = sparse_[e] - 1;
        const auto last = dense_.size() - 1;
        if (idx != last) {
            dense_[idx] = dense_[last];
            data_[idx] = std::move(data_[last]);
            sparse_[dense_[idx]] = static_cast<Entity>(idx + 1);
        }
        dense_.pop_back();
        data_.pop_back();
        sparse_[e] = kNullEntity;
    }

    std::vector<Entity>& entities() noexcept { return dense_; }
    const std::vector<Entity>& entities() const noexcept { return dense_; }
    std::vector<T>& values() noexcept { return data_; }
    const std::vector<T>& values() const noexcept { return data_; }
    std::size_t size() const override { return data_.size(); }

private:
    std::vector<Entity> sparse_;
    std::vector<Entity> dense_;
    std::vector<T> data_;
};

class World {
public:
    Entity create() {
        Entity e;
        if (!free_.empty()) {
            e = free_.back();
            free_.pop_back();
        } else {
            e = next_++;
        }
        if (alive_flags_.size() <= e) alive_flags_.resize(e + 1, false);
        alive_flags_[e] = true;
        ++alive_count_;
        return e;
    }

    void destroy(Entity e) {
        if (e == kNullEntity || e >= alive_flags_.size() || !alive_flags_[e]) return;
        alive_flags_[e] = false;
        --alive_count_;
        for (auto& entry : storages_) {
            entry.second->remove(e);
        }
        free_.push_back(e);
    }

    template <typename T>
    ComponentStorage<T>& storage() {
        const auto key = std::type_index(typeid(T));
        auto it = storages_.find(key);
        if (it == storages_.end()) {
            it = storages_.emplace(key, std::make_unique<ComponentStorage<T>>()).first;
        }
        return *static_cast<ComponentStorage<T>*>(it->second.get());
    }

    template <typename T>
    const ComponentStorage<T>& storage() const {
        const auto it = storages_.find(std::type_index(typeid(T)));
        if (it == storages_.end()) {
            throw std::runtime_error("component storage not found");
        }
        return *static_cast<const ComponentStorage<T>*>(it->second.get());
    }

    template <typename T>
    bool has_storage() const {
        return storages_.find(std::type_index(typeid(T))) != storages_.end();
    }

    template <typename T>
    T& add(Entity e, T value) {
        return storage<T>().add(e, std::move(value));
    }

    template <typename T>
    T* get(Entity e) {
        return storage<T>().get(e);
    }

    template <typename T>
    const T* get(Entity e) const {
        if (!has_storage<T>()) return nullptr;
        return storage<T>().get(e);
    }

    template <typename T>
    bool has(Entity e) {
        return storage<T>().has(e);
    }

    std::size_t alive() const { return alive_count_; }

    void clear() {
        storages_.clear();
        free_.clear();
        alive_flags_.clear();
        next_ = 1;
        alive_count_ = 0;
    }

    Entity create_with_id(Entity e) {
        if (e == kNullEntity) return create();
        if (alive_flags_.size() <= e) alive_flags_.resize(e + 1, false);
        if (!alive_flags_[e]) {
            alive_flags_[e] = true;
            ++alive_count_;
        }
        if (next_ <= e) next_ = e + 1;
        return e;
    }

private:
    Entity next_ = 1;
    std::size_t alive_count_ = 0;
    std::vector<bool> alive_flags_;
    std::vector<Entity> free_;
    std::unordered_map<std::type_index, std::unique_ptr<IStorage>> storages_;
};

// 固定种子的确定性随机源：同一配置 + 同一种子 => 完全一致的轨迹。
class Rng {
public:
    explicit Rng(std::uint32_t seed) : gen_(seed) {}

    double uniform() {
        return std::uniform_real_distribution<double>(0.0, 1.0)(gen_);
    }

    double range(double lo, double hi) {
        return lo + (hi - lo) * uniform();
    }

    int uniform_int(int lo, int hi) {
        return std::uniform_int_distribution<int>(lo, hi)(gen_);
    }

    std::string state() const {
        std::ostringstream out;
        out << gen_;
        return out.str();
    }

    void set_state(const std::string& saved) {
        std::istringstream in(saved);
        in >> gen_;
    }

private:
    std::mt19937 gen_;
};

} // namespace simu
