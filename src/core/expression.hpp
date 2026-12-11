#pragma once

#include "core/components.hpp"
#include "core/ecs.hpp"

#include <cctype>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace simu {

inline double resolve_field(World& world, Entity e, const std::string& token) {
    const auto dot = token.find('.');
    if (dot == std::string::npos) return 0.0;
    const auto component = token.substr(0, dot);
    const auto field = token.substr(dot + 1);

    if (component == "Species") {
        if (const auto* s = world.get<Species>(e)) {
            if (field == "energy") return s->energy;
            if (field == "kind") return static_cast<double>(s->kind);
        }
    } else if (component == "Position") {
        if (const auto* p = world.get<Position>(e)) {
            if (field == "x") return p->x;
            if (field == "y") return p->y;
        }
    } else if (component == "Velocity") {
        if (const auto* v = world.get<Velocity>(e)) {
            if (field == "x") return v->x;
            if (field == "y") return v->y;
        }
    }
    return 0.0;
}

namespace detail {

inline std::string trim_expr(const std::string& s) {
    std::size_t b = 0;
    std::size_t e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

inline std::vector<std::string> split_on(const std::string& s, const std::string& token) {
    std::vector<std::string> out;
    std::size_t start = 0;
    while (true) {
        const auto pos = s.find(token, start);
        if (pos == std::string::npos) {
            out.push_back(trim_expr(s.substr(start)));
            break;
        }
        out.push_back(trim_expr(s.substr(start, pos - start)));
        start = pos + token.size();
    }
    return out;
}

inline double operand(World& world, Entity e, const std::string& token) {
    try {
        return std::stod(token);
    } catch (...) {
        return resolve_field(world, e, token);
    }
}

inline bool eval_clause(World& world, Entity e, const std::string& raw) {
    const auto clause = trim_expr(raw);
    static const std::vector<std::pair<std::string, int>> operators = {
        {">=", 0}, {"<=", 1}, {"==", 2}, {"!=", 3}, {">", 4}, {"<", 5}
    };
    for (const auto& op : operators) {
        const auto pos = clause.find(op.first);
        if (pos == std::string::npos) continue;
        const auto lhs = trim_expr(clause.substr(0, pos));
        const auto rhs = trim_expr(clause.substr(pos + op.first.size()));
        const double l = resolve_field(world, e, lhs);
        const double r = operand(world, e, rhs);
        switch (op.second) {
            case 0: return l >= r;
            case 1: return l <= r;
            case 2: return std::fabs(l - r) < 1e-9;
            case 3: return std::fabs(l - r) >= 1e-9;
            case 4: return l > r;
            case 5: return l < r;
            default: return false;
        }
    }
    return false;
}

} // namespace detail

// 规则表达式求值：支持 "A.field > 80 and B.field < 5 or C.field == 1"。
inline bool eval_rule(World& world, Entity e, const std::string& expression) {
    std::string normalized = expression;
    for (;;) {
        const auto pos = normalized.find("&&");
        if (pos == std::string::npos) break;
        normalized.replace(pos, 2, " and ");
    }
    for (;;) {
        const auto pos = normalized.find("||");
        if (pos == std::string::npos) break;
        normalized.replace(pos, 2, " or ");
    }

    for (const auto& or_part : detail::split_on(normalized, " or ")) {
        bool all = true;
        for (const auto& and_part : detail::split_on(or_part, " and ")) {
            if (!detail::eval_clause(world, e, and_part)) {
                all = false;
                break;
            }
        }
        if (all) return true;
    }
    return false;
}

} // namespace simu
