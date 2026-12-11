#pragma once

#include <cctype>
#include <cstdint>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace simu {

// 通用配置值：支持标量、映射、列表，用于承载 YAML 子集解析结果。
struct Value {
    enum class Kind { Null, Scalar, Map, List };

    Kind kind = Kind::Null;
    std::string scalar;
    std::map<std::string, Value> map;
    std::vector<Value> list;

    bool is_null() const { return kind == Kind::Null; }
    bool is_scalar() const { return kind == Kind::Scalar; }
    bool is_map() const { return kind == Kind::Map; }
    bool is_list() const { return kind == Kind::List; }

    const Value* find(const std::string& key) const {
        if (kind != Kind::Map) return nullptr;
        const auto it = map.find(key);
        return it == map.end() ? nullptr : &it->second;
    }

    std::string as_string(const std::string& fallback = "") const {
        return kind == Kind::Scalar ? scalar : fallback;
    }

    int as_int(int fallback = 0) const {
        if (kind != Kind::Scalar) return fallback;
        try {
            return std::stoi(scalar);
        } catch (...) {
            return fallback;
        }
    }

    double as_double(double fallback = 0.0) const {
        if (kind != Kind::Scalar) return fallback;
        try {
            return std::stod(scalar);
        } catch (...) {
            return fallback;
        }
    }

    bool as_bool(bool fallback = false) const {
        if (kind != Kind::Scalar) return fallback;
        if (scalar == "true" || scalar == "yes" || scalar == "1") return true;
        if (scalar == "false" || scalar == "no" || scalar == "0") return false;
        return fallback;
    }

    std::vector<std::string> as_string_list() const {
        std::vector<std::string> out;
        if (kind == Kind::List) {
            for (const auto& item : list) {
                if (item.is_scalar()) out.push_back(item.scalar);
            }
        } else if (kind == Kind::Scalar && !scalar.empty()) {
            out.push_back(scalar);
        }
        return out;
    }
};

namespace detail {

inline std::string trim(const std::string& s) {
    std::size_t b = 0;
    std::size_t e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}

inline std::string unquote(const std::string& s) {
    if (s.size() >= 2 && (s.front() == '"' || s.front() == '\'')) {
        const char q = s.front();
        if (s.back() == q) return s.substr(1, s.size() - 2);
    }
    return s;
}

inline std::string strip_comment(const std::string& line) {
    char quote = 0;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if ((c == '"' || c == '\'') && quote == 0) {
            quote = c;
        } else if (c == quote && quote != 0) {
            quote = 0;
        } else if (c == '#' && quote == 0) {
            return line.substr(0, i);
        }
    }
    return line;
}

inline std::size_t find_colon(const std::string& s) {
    char quote = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if ((c == '"' || c == '\'') && quote == 0) {
            quote = c;
        } else if (c == quote && quote != 0) {
            quote = 0;
        } else if (c == ':' && quote == 0) {
            return i;
        }
    }
    return std::string::npos;
}

// 解析 {a: 1, b: [x, y]} 形式的 flow 结构。
class FlowParser {
public:
    explicit FlowParser(const std::string& text) : s_(text) {}

    Value parse() { return parse_value(); }

private:
    const std::string& s_;
    std::size_t i_ = 0;

    void skip_space() {
        while (i_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[i_]))) ++i_;
    }

    std::string next_token() {
        skip_space();
        if (i_ >= s_.size()) return {};
        const char c = s_[i_];
        if (c == '"' || c == '\'') {
            const char q = c;
            ++i_;
            std::string out;
            while (i_ < s_.size()) {
                const char ch = s_[i_++];
                if (ch == '\\' && i_ < s_.size() && s_[i_] == q) {
                    out.push_back(q);
                    ++i_;
                    continue;
                }
                if (ch == q) break;
                out.push_back(ch);
            }
            return out;
        }
        const auto start = i_;
        while (i_ < s_.size()) {
            const char ch = s_[i_];
            if (ch == ',' || ch == ']' || ch == '}' || ch == ':') break;
            if (std::isspace(static_cast<unsigned char>(ch))) break;
            ++i_;
        }
        return s_.substr(start, i_ - start);
    }

    Value parse_value() {
        skip_space();
        if (i_ >= s_.size()) return {};
        const char c = s_[i_];
        if (c == '{') {
            ++i_;
            Value v;
            v.kind = Value::Kind::Map;
            while (i_ < s_.size()) {
                skip_space();
                if (i_ >= s_.size()) break;
                if (s_[i_] == '}') { ++i_; break; }
                const auto key = unquote(trim(next_token()));
                skip_space();
                if (i_ < s_.size() && s_[i_] == ':') ++i_;
                v.map[key] = parse_value();
                skip_space();
                if (i_ < s_.size() && s_[i_] == ',') ++i_;
            }
            return v;
        }
        if (c == '[') {
            ++i_;
            Value v;
            v.kind = Value::Kind::List;
            while (i_ < s_.size()) {
                skip_space();
                if (i_ >= s_.size()) break;
                if (s_[i_] == ']') { ++i_; break; }
                v.list.push_back(parse_value());
                skip_space();
                if (i_ < s_.size() && s_[i_] == ',') ++i_;
            }
            return v;
        }
        Value v;
        v.kind = Value::Kind::Scalar;
        v.scalar = next_token();
        return v;
    }
};

} // namespace detail

// 仅支持本项目配置所需的 YAML 子集：缩进 map/list、flow 结构、基础标量。
// 不支持锚点、多行字符串等高级特性；后续可直接替换为 yaml-cpp。
class YamlParser {
public:
    explicit YamlParser(const std::string& text) {
        std::istringstream in(text);
        std::string raw;
        while (std::getline(in, raw)) {
            if (!raw.empty() && raw.back() == '\r') raw.pop_back();
            const auto line = detail::strip_comment(raw);
            if (detail::trim(line).empty()) continue;
            int indent = 0;
            while (indent < static_cast<int>(line.size()) && line[indent] == ' ') ++indent;
            lines_.push_back({indent, detail::trim(line)});
        }
    }

    Value parse() {
        if (lines_.empty()) return {};
        return parse_block(-1);
    }

private:
    struct Line {
        int indent;
        std::string text;
    };

    std::vector<Line> lines_;
    std::size_t pos_ = 0;

    static bool is_list_item(const std::string& t) {
        return t == "-" || (t.size() >= 2 && t[0] == '-' && std::isspace(static_cast<unsigned char>(t[1])));
    }

    static Value scalar_or_flow(const std::string& rest) {
        if (!rest.empty() && (rest.front() == '{' || rest.front() == '[')) {
            return detail::FlowParser(rest).parse();
        }
        Value v;
        v.kind = Value::Kind::Scalar;
        v.scalar = detail::unquote(rest);
        return v;
    }

    // 以子块第一行的实际缩进为准，避免假设父级缩进 +1。
    Value parse_block(int parent_indent) {
        if (pos_ >= lines_.size() || lines_[pos_].indent <= parent_indent) return {};
        const int child_indent = lines_[pos_].indent;
        return is_list_item(lines_[pos_].text) ? parse_list(child_indent) : parse_map(child_indent);
    }

    Value parse_list(int indent) {
        Value v;
        v.kind = Value::Kind::List;
        while (pos_ < lines_.size() && lines_[pos_].indent == indent && is_list_item(lines_[pos_].text)) {
            const auto content = detail::trim(lines_[pos_].text.substr(1));
            ++pos_;
            if (content.empty()) {
                v.list.push_back(parse_block(indent));
                continue;
            }
            if (content.front() == '{' || content.front() == '[') {
                v.list.push_back(detail::FlowParser(content).parse());
                continue;
            }
            const auto colon = detail::find_colon(content);
            if (colon == std::string::npos) {
                v.list.push_back(scalar_or_flow(content));
                continue;
            }
            Value item;
            item.kind = Value::Kind::Map;
            const auto key = detail::unquote(detail::trim(content.substr(0, colon)));
            const auto rest = detail::trim(content.substr(colon + 1));
            const int item_indent = lines_[pos_ - 1].indent;
            item.map[key] = rest.empty() ? parse_block(item_indent) : scalar_or_flow(rest);

            // 同一列表项的续行：缩进更深且不是新的 "- " 项，合并进当前映射。
            while (pos_ < lines_.size() && lines_[pos_].indent > indent && !is_list_item(lines_[pos_].text)) {
                const auto line = lines_[pos_].text;
                const int line_indent = lines_[pos_].indent;
                ++pos_;
                const auto continuation_colon = detail::find_colon(line);
                if (continuation_colon == std::string::npos) continue;
                const auto continuation_key = detail::unquote(detail::trim(line.substr(0, continuation_colon)));
                const auto continuation_rest = detail::trim(line.substr(continuation_colon + 1));
                item.map[continuation_key] =
                    continuation_rest.empty() ? parse_block(line_indent) : scalar_or_flow(continuation_rest);
            }
            v.list.push_back(std::move(item));
        }
        return v;
    }

    Value parse_map(int indent) {
        Value v;
        v.kind = Value::Kind::Map;
        while (pos_ < lines_.size() && lines_[pos_].indent == indent && !is_list_item(lines_[pos_].text)) {
            const auto text = lines_[pos_].text;
            ++pos_;
            const auto colon = detail::find_colon(text);
            if (colon == std::string::npos) continue;
            const auto key = detail::unquote(detail::trim(text.substr(0, colon)));
            const auto rest = detail::trim(text.substr(colon + 1));
            v.map[key] = rest.empty() ? parse_block(indent) : scalar_or_flow(rest);
        }
        return v;
    }
};

struct WorldConfig {
    std::string time = "fixed";
    double dt = 0.016;
    int max_steps_per_frame = 5;
    std::uint32_t seed = 42;
    bool deterministic = true;
};

struct EntityGroup {
    std::vector<std::string> archetype;
    int count = 0;
    Value spawn;
};

struct SystemConfig {
    std::string id;
    std::string plugin;
    std::vector<std::string> reads;
    std::vector<std::string> writes;
};

struct RuleConfig {
    std::string when;
    Value then;
};

struct OutputConfig {
    std::vector<std::string> metrics;
    std::string interval = "1s";
    std::string format = "csv";
};

struct ScenarioConfig {
    std::string scenario = "ecology";
    int version = 1;
    WorldConfig world;
    std::map<std::string, Value> components;
    std::vector<EntityGroup> entities;
    std::vector<SystemConfig> systems;
    std::vector<RuleConfig> rules;
    OutputConfig output;
};

inline ScenarioConfig load_scenario(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open scenario file: " + path);
    std::ostringstream buffer;
    buffer << file.rdbuf();
    const auto root = YamlParser(buffer.str()).parse();
    if (!root.is_map()) throw std::runtime_error("scenario root must be a mapping");

    ScenarioConfig cfg;
    if (const auto* v = root.find("scenario")) cfg.scenario = v->as_string(cfg.scenario);
    if (const auto* v = root.find("version")) cfg.version = v->as_int(cfg.version);

    if (const auto* w = root.find("world")) {
        if (const auto* v = w->find("time")) cfg.world.time = v->as_string(cfg.world.time);
        if (const auto* v = w->find("dt")) cfg.world.dt = v->as_double(cfg.world.dt);
        if (const auto* v = w->find("maxStepsPerFrame")) cfg.world.max_steps_per_frame = v->as_int(cfg.world.max_steps_per_frame);
        if (const auto* v = w->find("seed")) cfg.world.seed = static_cast<std::uint32_t>(v->as_int(static_cast<int>(cfg.world.seed)));
        if (const auto* v = w->find("deterministic")) cfg.world.deterministic = v->as_bool(cfg.world.deterministic);
    }

    if (const auto* c = root.find("components")) {
        if (c->is_map()) cfg.components = c->map;
    }

    if (const auto* e = root.find("entities")) {
        for (const auto& item : e->list) {
            EntityGroup group;
            if (const auto* v = item.find("archetype")) group.archetype = v->as_string_list();
            if (const auto* v = item.find("count")) group.count = v->as_int(0);
            if (const auto* v = item.find("spawn")) group.spawn = *v;
            cfg.entities.push_back(std::move(group));
        }
    }

    if (const auto* s = root.find("systems")) {
        for (const auto& item : s->list) {
            SystemConfig system;
            if (const auto* v = item.find("id")) system.id = v->as_string();
            if (const auto* v = item.find("plugin")) system.plugin = v->as_string();
            if (const auto* v = item.find("reads")) system.reads = v->as_string_list();
            if (const auto* v = item.find("writes")) system.writes = v->as_string_list();
            cfg.systems.push_back(std::move(system));
        }
    }

    if (const auto* r = root.find("rules")) {
        for (const auto& item : r->list) {
            RuleConfig rule;
            if (const auto* v = item.find("when")) rule.when = v->as_string();
            if (const auto* v = item.find("then")) rule.then = *v;
            cfg.rules.push_back(std::move(rule));
        }
    }

    if (const auto* o = root.find("outputs")) {
        if (const auto* v = o->find("metrics")) cfg.output.metrics = v->as_string_list();
        if (const auto* v = o->find("interval")) cfg.output.interval = v->as_string(cfg.output.interval);
        if (const auto* v = o->find("format")) cfg.output.format = v->as_string(cfg.output.format);
    }

    return cfg;
}

} // namespace simu
