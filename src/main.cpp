#include "core/config.hpp"
#include "core/ecs.hpp"
#include "core/engine.hpp"

#include <cstdio>
#include <exception>
#include <string>
#include <utility>

namespace {

struct Options {
    std::string config = "configs/ecology.yaml";
    std::string output = "output/ecology_metrics.csv";
    std::string save_snapshot;
    std::string replay_snapshot;
    int steps = 600;
};

Options parse_options(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            options.config = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            options.output = argv[++i];
        } else if (arg == "--steps" && i + 1 < argc) {
            options.steps = std::stoi(argv[++i]);
        } else if (arg == "--snapshot" && i + 1 < argc) {
            options.save_snapshot = argv[++i];
        } else if (arg == "--replay" && i + 1 < argc) {
            options.replay_snapshot = argv[++i];
        } else if (arg == "--help") {
            std::printf("usage: simucore [--config FILE] [--steps N] [--out FILE] "
                        "[--snapshot FILE] [--replay FILE]\n");
        }
    }
    return options;
}

void print_schedule(const simu::Engine& engine) {
    std::printf("system DAG (%zu layers):\n", engine.scheduler().layers().size());
    for (std::size_t layer = 0; layer < engine.scheduler().layers().size(); ++layer) {
        std::printf("  layer %zu:", layer);
        for (const auto index : engine.scheduler().layers()[layer]) {
            std::printf(" %s", engine.scheduler().systems()[index].id.c_str());
        }
        std::printf("\n");
    }
}

void print_tail(const simu::Metrics& metrics, std::size_t count) {
    if (metrics.columns.empty()) return;
    std::printf("\nmetric columns:");
    for (const auto& column : metrics.columns) std::printf(" %s", column.c_str());
    std::printf("\nlast samples:\n");
    const auto begin = metrics.rows.size() > count ? metrics.rows.end() - count : metrics.rows.begin();
    for (auto it = begin; it != metrics.rows.end(); ++it) {
        std::printf("  ");
        for (std::size_t i = 0; i < it->size(); ++i) {
            std::printf("%s%.3f", i ? "  " : "", (*it)[i]);
        }
        std::printf("\n");
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--rng-test") {
        simu::Rng a(42);
        for (int i = 0; i < 137; ++i) a.uniform();
        const auto saved = a.state();
        const double expected = a.uniform();
        simu::Rng b(42);
        b.set_state(saved);
        const double actual = b.uniform();
        std::printf("rng restore: expected=%.17g actual=%.17g match=%d\n",
                    expected, actual, expected == actual);
        return 0;
    }

    const auto options = parse_options(argc, argv);
    try {
        auto config = simu::load_scenario(options.config);
        simu::Engine engine(std::move(config));
        engine.build();
        print_schedule(engine);
        std::printf("deterministic: %s, workers: %zu\n",
                    engine.config().world.deterministic ? "yes" : "no",
                    engine.jobs().worker_count());

        if (!options.replay_snapshot.empty()) {
            engine.load_snapshot(options.replay_snapshot);
        }
        std::printf("\ninitial entities: %zu\n", engine.world().alive());
        engine.run(options.steps, options.output);
        if (!options.save_snapshot.empty()) engine.save_snapshot(options.save_snapshot);
        std::printf("final entities:  %zu\n", engine.world().alive());
        std::printf("metrics written to %s\n", options.output.c_str());
        print_tail(engine.metrics(), 6);
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
}
