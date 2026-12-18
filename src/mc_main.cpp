// Monte Carlo testing: fly a mission many times under randomized wind,
// gusts, sensor errors, aircraft model errors and faults, then check the
// results against pass/fail gates. Exits 1 if any gate fails, so it can
// gate CI.
//
// Usage: lettuce_mc [--mission m.json] [--runs N] [--seed S] [--report out.json]
//                   [--threads T] [--no-faults] [--run I]
//
// --run I prints run I's mission file instead, so a failing run can be
// replayed exactly:  lettuce_mc --seed 1 --run 17 > run17.json
//                    lettuce --mission run17.json --replay run17_replay.json

#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "lettuce/montecarlo.hpp"

using namespace lettuce;

namespace {
void usage(const char* argv0) {
    std::cerr << "usage: " << argv0
              << " [--mission m.json] [--runs N] [--seed S] [--report out.json]\n"
                 "       [--threads T] [--no-faults] [--run I]\n";
}
}  // namespace

int main(int argc, char** argv) {
    std::string missionPath, reportPath;
    McConfig cfg;
    int single = -1;
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (std::strcmp(a, "--mission") == 0 && i + 1 < argc) missionPath = argv[++i];
        else if (std::strcmp(a, "--runs") == 0 && i + 1 < argc) cfg.runs = std::atoi(argv[++i]);
        else if (std::strcmp(a, "--seed") == 0 && i + 1 < argc) cfg.seed = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        else if (std::strcmp(a, "--report") == 0 && i + 1 < argc) reportPath = argv[++i];
        else if (std::strcmp(a, "--threads") == 0 && i + 1 < argc) cfg.threads = std::atoi(argv[++i]);
        else if (std::strcmp(a, "--no-faults") == 0) cfg.dispersions.faultProbability = 0.0;
        else if (std::strcmp(a, "--run") == 0 && i + 1 < argc) single = std::atoi(argv[++i]);
        else { usage(argv[0]); return 2; }
    }
    if (cfg.runs < 1 || cfg.runs > 100000) { std::cerr << "--runs must be 1-100000\n"; return 2; }

    MissionSpec base = MissionSpec::demo();
    if (!missionPath.empty()) {
        std::ifstream in(missionPath);
        if (!in) { std::cerr << "could not open " << missionPath << '\n'; return 2; }
        std::stringstream buf;
        buf << in.rdbuf();
        try {
            base = parseMission(buf.str());
        } catch (const std::exception& e) {
            std::cerr << missionPath << ": " << e.what() << '\n';
            return 2;
        }
        if (base.search.enabled) {
            std::cerr << missionPath << ": Monte Carlo flies waypoint missions, not searches\n";
            return 2;
        }
    }

    if (single >= 0) {
        std::cout << missionToJson(disperse(base, cfg.dispersions, cfg.seed, single)) << '\n';
        return 0;
    }

    const McReport rep = runMonteCarlo(base, cfg);
    printMcSummary(std::cout, rep, base);
    if (!reportPath.empty()) {
        std::ofstream out(reportPath);
        if (!out) { std::cerr << "could not open " << reportPath << '\n'; return 2; }
        writeMcReport(out, rep, base);
        std::cout << "  report written to " << reportPath << '\n';
    }
    return rep.passed ? 0 : 1;
}
