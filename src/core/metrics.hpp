#pragma once

#include <algorithm>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace simu {

struct Metrics {
    mutable std::mutex mutex_;
    std::vector<std::string> columns;
    std::vector<std::vector<double>> rows;

    void record(double time, const std::map<std::string, double>& values) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (columns.empty()) {
            columns.push_back("time");
            for (const auto& pair : values) columns.push_back(pair.first);
        }
        std::vector<double> row;
        row.push_back(time);
        for (const auto& column : columns) {
            if (column == "time") continue;
            const auto it = values.find(column);
            row.push_back(it == values.end() ? 0.0 : it->second);
        }
        rows.push_back(std::move(row));
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        columns.clear();
        rows.clear();
    }

    void write_csv(const std::string& path) const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::ofstream out(path);
        if (!out) return;
        for (std::size_t i = 0; i < columns.size(); ++i) {
            if (i) out << ',';
            out << columns[i];
        }
        out << '\n';
        for (const auto& row : rows) {
            for (std::size_t i = 0; i < row.size(); ++i) {
                if (i) out << ',';
                out << row[i];
            }
            out << '\n';
        }
    }
};

} // namespace simu
