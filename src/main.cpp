// Fly a mission and print a summary. Without --mission, flies the built-in
// survey box demo.
//
// Usage: lettuce [--mission m.json] [--csv out.csv] [--replay out.json]
//                [--euler] [--wind EAST NORTH] [--gusts SIGMA] [--seed N]
//                [--no-sensors] [--direct] [--fault TYPE START DURATION]
//                [--origin LAT LON] [--dump-mission]
//
// TYPE is gpsLoss, linkLoss or engineOut; DURATION 0 means until the end.

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "lettuce/mission.hpp"
#include "lettuce/replay.hpp"

using namespace lettuce;

namespace {

void usage(const char* argv0) {
    std::cerr << "usage: " << argv0
              << " [--mission m.json] [--csv out.csv] [--replay out.json]\n"
                 "       [--euler] [--wind EAST NORTH] [--gusts SIGMA] [--seed N]\n"
                 "       [--no-sensors] [--direct] [--fault TYPE START DURATION]\n"
                 "       [--origin LAT LON] [--dump-mission]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string missionPath, csvPath, replayPath;
    bool euler = false, dump = false, windOverride = false, noSensors = false, direct = false;
    double windE = 0.0, windN = 0.0, gusts = -1.0;
    long seed = -1;
    bool originSet = false;
    double originLat = 0.0, originLon = 0.0;
    std::vector<Fault> extraFaults;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--mission") == 0 && i + 1 < argc) {
            missionPath = argv[++i];
        } else if (std::strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csvPath = argv[++i];
        } else if (std::strcmp(argv[i], "--replay") == 0 && i + 1 < argc) {
            replayPath = argv[++i];
        } else if (std::strcmp(argv[i], "--euler") == 0) {
            euler = true;
        } else if (std::strcmp(argv[i], "--dump-mission") == 0) {
            dump = true;
        } else if (std::strcmp(argv[i], "--origin") == 0 && i + 2 < argc) {
            originLat = std::atof(argv[++i]);
            originLon = std::atof(argv[++i]);
            originSet = true;
        } else if (std::strcmp(argv[i], "--no-sensors") == 0) {
            noSensors = true;
        } else if (std::strcmp(argv[i], "--direct") == 0) {
            direct = true;
        } else if (std::strcmp(argv[i], "--gusts") == 0 && i + 1 < argc) {
            gusts = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            seed = std::atol(argv[++i]);
        } else if (std::strcmp(argv[i], "--fault") == 0 && i + 3 < argc) {
            Fault f;
            const std::string type = argv[++i];
            if (type == "gpsLoss") f.type = Fault::Type::GpsLoss;
            else if (type == "linkLoss") f.type = Fault::Type::LinkLoss;
            else if (type == "engineOut") f.type = Fault::Type::EngineOut;
            else {
                usage(argv[0]);
                return 1;
            }
            f.start = std::atof(argv[++i]);
            f.duration = std::atof(argv[++i]);
            extraFaults.push_back(f);
        } else if (std::strcmp(argv[i], "--wind") == 0 && i + 2 < argc) {
            windE = std::atof(argv[++i]);
            windN = std::atof(argv[++i]);
            windOverride = true;
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    MissionSpec mission = MissionSpec::demo();
    if (!missionPath.empty()) {
        std::ifstream in(missionPath);
        if (!in) {
            std::cerr << "could not open " << missionPath << '\n';
            return 1;
        }
        std::stringstream buf;
        buf << in.rdbuf();
        try {
            mission = parseMission(buf.str());
        } catch (const std::exception& e) {
            std::cerr << missionPath << ": " << e.what() << '\n';
            return 1;
        }
    }

    // Command-line overrides, mainly for quick experiments with the demo.
    if (windOverride) {
        mission.windSpeed = std::hypot(windE, windN);
        mission.windFromDeg = std::fmod(rad2deg(std::atan2(windE, windN)) + 180.0 + 360.0, 360.0);
        std::ostringstream n;
        n << mission.name << ", wind " << windE << " E / " << windN << " N m/s";
        mission.name = n.str();
    }
    if (euler) {
        mission.sim.integrator = Integrator::Euler;
        mission.name += ", Euler";
    }
    if (noSensors) {
        mission.sim.sensors.enabled = false;
        mission.name += ", perfect sensors";
    }
    if (direct) {
        mission.guidance.pathFollowing = false;
        mission.name += ", direct-to-waypoint";
    }
    if (gusts >= 0.0) {
        mission.sim.environment.gustSigma = gusts;
        std::ostringstream n;
        n << mission.name << ", gusts " << gusts << " m/s";
        mission.name = n.str();
    }
    if (originSet) mission.origin = {true, originLat, originLon, ""};
    if (seed >= 0) mission.sim.sensors.seed = static_cast<std::uint32_t>(seed);
    for (const Fault& f : extraFaults) {
        mission.sim.faults.push_back(f);
        std::ostringstream n;
        n << mission.name << ", "
          << (f.type == Fault::Type::GpsLoss ? "GPS loss" : f.type == Fault::Type::LinkLoss ? "lost link" : "engine out")
          << " at " << f.start << " s";
        if (f.duration > 0.0) n << " for " << f.duration << " s";
        mission.name = n.str();
    }

    if (dump) {
        std::cout << missionToJson(mission) << '\n';
        return 0;
    }

    Simulation sim = buildSimulation(mission);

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
        recorder.write(out, mission, r);
    }

    std::cout << std::fixed << std::setprecision(1)
              << mission.name << ": " << (r.missionComplete ? "COMPLETE" : "INCOMPLETE")
              << " (" << r.outcomeText << ")\n"
              << "  waypoints reached: " << r.waypointsReached << '/' << mission.waypoints.size() << '\n'
              << "  flight time:       " << r.time << " s\n"
              << "  min altitude:      " << r.minAltitude << " m\n"
              << "  max bank:          " << r.maxBankDeg << " deg\n"
              << "  cross-track:       max " << r.maxCrossTrack << " m, RMS " << r.rmsCrossTrack << " m\n"
              << "  max nav error:     " << r.maxEstError << " m (estimate vs truth)\n"
              << "  final position:    E " << s.pos.x << ", N " << s.pos.y << ", alt " << s.pos.z
              << " m\n";
    if (!csvPath.empty()) std::cout << "  log written to:    " << csvPath << '\n';
    if (!replayPath.empty()) {
        std::cout << "  replay written to: " << replayPath << " (" << recorder.frameCount()
                  << " frames)\n";
    }

    return r.missionComplete ? 0 : 2;
}
