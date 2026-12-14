// Demo: fly a survey-box mission with altitude changes and print a summary.
//
// Usage: uav_sim [--csv out.csv] [--replay out.json] [--euler] [--wind EAST NORTH]

#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "uavsim/replay.hpp"
#include "uavsim/sim.hpp"

using namespace uavsim;

int main(int argc, char** argv) {
    std::string csvPath;
    std::string replayPath;
    SimConfig cfg;
    Vec3 wind;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csvPath = argv[++i];
        } else if (std::strcmp(argv[i], "--replay") == 0 && i + 1 < argc) {
            replayPath = argv[++i];
        } else if (std::strcmp(argv[i], "--euler") == 0) {
            cfg.integrator = Integrator::Euler;
        } else if (std::strcmp(argv[i], "--wind") == 0 && i + 2 < argc) {
            wind.x = std::atof(argv[++i]);
            wind.y = std::atof(argv[++i]);
        } else {
            std::cerr << "usage: " << argv[0]
                      << " [--csv out.csv] [--replay out.json] [--euler] [--wind E N]\n";
            return 1;
        }
    }

    // Start at the origin, 100 m up, flying North at 30 m/s.
    AircraftState start;
    start.pos = {0.0, 0.0, 100.0};
    start.airspeed = 30.0;
    start.heading = 0.0;

    const AircraftParams params{};
    Aircraft aircraft(params, start);
    aircraft.wind = wind;

    // A 1.5 km survey box with a climb, a speed change, and a return leg.
    const std::vector<Waypoint> mission = {
        {{0.0, 1500.0, 120.0}, 30.0},
        {{1500.0, 1500.0, 150.0}, 32.0},
        {{1500.0, 0.0, 150.0}, 35.0},
        {{0.0, 0.0, 100.0}, 28.0},
    };

    Simulation sim(aircraft, Autopilot{}, Navigator{mission}, cfg);

    ReplayRecorder recorder(10.0);  // 10 Hz is plenty for smooth playback
    if (!replayPath.empty()) {
        sim.setObserver([&recorder](const Frame& f) { recorder.onFrame(f); });
    }

    std::ofstream csv;
    if (!csvPath.empty()) {
        csv.open(csvPath);
        if (!csv) {
            std::cerr << "could not open " << csvPath << '\n';
            return 1;
        }
    }

    const SimResult r = sim.run(csvPath.empty() ? nullptr : &csv);
    const AircraftState& s = sim.aircraft().state();

    if (!replayPath.empty()) {
        std::ofstream out(replayPath);
        if (!out) {
            std::cerr << "could not open " << replayPath << '\n';
            return 1;
        }
        std::ostringstream name;
        name << "Survey box";
        if (wind.x != 0.0 || wind.y != 0.0) {
            name << ", wind " << wind.x << " E / " << wind.y << " N m/s";
        }
        if (cfg.integrator == Integrator::Euler) name << ", Euler";
        recorder.write(out, name.str(), mission, wind, cfg, params, r);
    }

    std::cout << std::fixed << std::setprecision(1)
              << "Mission " << (r.missionComplete ? "COMPLETE" : "INCOMPLETE") << '\n'
              << "  waypoints reached: " << r.waypointsReached << '/' << mission.size() << '\n'
              << "  flight time:       " << r.time << " s\n"
              << "  min altitude:      " << r.minAltitude << " m\n"
              << "  max bank:          " << r.maxBankDeg << " deg\n"
              << "  final position:    E " << s.pos.x << ", N " << s.pos.y << ", alt " << s.pos.z
              << " m\n";
    if (!csvPath.empty()) std::cout << "  log written to:    " << csvPath << '\n';
    if (!replayPath.empty()) {
        std::cout << "  replay written to: " << replayPath << " (" << recorder.frameCount()
                  << " frames)\n";
    }

    return r.missionComplete ? 0 : 2;
}
