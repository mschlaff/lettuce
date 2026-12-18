// Fly a mission and print a summary. Without --mission, flies the built-in
// survey box demo.
//
// Usage: lettuce [--mission m.json] [--csv out.csv] [--replay out.json]
//                [--euler] [--wind EAST NORTH] [--gusts SIGMA] [--seed N]
//                [--no-sensors] [--direct] [--fault TYPE START DURATION]
//                [--origin LAT LON] [--dump-mission]
//                [--team N] [--drop P] [--no-separation] [--on V] [--energy WH]
//                [--search N]
//
// TYPE is gpsLoss, linkLoss or engineOut; DURATION 0 means until the end.
// --team N flies the team demo with N aircraft (or use a mission file with
// a "team" section); --drop sets the chance each radio message is lost;
// --search N flies the search and supply drop demo with N aircraft (1-6);
// --on V makes the following --fault happen to aircraft V.

#include <algorithm>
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
                 "       [--origin LAT LON] [--dump-mission]\n"
                 "       [--team N] [--drop P] [--no-separation] [--on V] [--energy WH] [--search N]\n";
}

}  // namespace

namespace {
// One line on the camera: how many targets were found, and how well.
void printCamera(const std::vector<lettuce::LocatedTarget>& located) {
    if (located.empty()) return;
    int found = 0;
    double sum = 0.0, worst = 0.0, cueSum = 0.0;
    for (const lettuce::LocatedTarget& l : located) {
        cueSum += l.cueError;
        if (!l.located) continue;
        ++found;
        sum += l.error;
        worst = std::max(worst, l.error);
    }
    std::cout << "  camera:            located " << found << " of " << located.size() << " targets";
    if (found) std::cout << ", mean error " << sum / found << " m, worst " << worst << " m";
    std::cout << " (reported " << cueSum / static_cast<double>(located.size()) << " m off on average)\n";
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
    int teamSize = 0, searchSize = 0, faultVehicle = 1;
    double drop = -1.0, energyWh = -1.0;
    bool noSeparation = false;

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
            f.vehicle = faultVehicle;
            extraFaults.push_back(f);
        } else if (std::strcmp(argv[i], "--team") == 0 && i + 1 < argc) {
            teamSize = std::atoi(argv[++i]);
            if (teamSize < 2 || teamSize > 8) {
                std::cerr << "--team needs 2 to 8 aircraft\n";
                return 1;
            }
        } else if (std::strcmp(argv[i], "--search") == 0 && i + 1 < argc) {
            searchSize = std::atoi(argv[++i]);
            if (searchSize < 1 || searchSize > 6) {
                std::cerr << "--search needs 1 to 6 aircraft\n";
                return 1;
            }
        } else if (std::strcmp(argv[i], "--drop") == 0 && i + 1 < argc) {
            drop = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--energy") == 0 && i + 1 < argc) {
            energyWh = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--no-separation") == 0) {
            noSeparation = true;
        } else if (std::strcmp(argv[i], "--on") == 0 && i + 1 < argc) {
            faultVehicle = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--wind") == 0 && i + 2 < argc) {
            windE = std::atof(argv[++i]);
            windN = std::atof(argv[++i]);
            windOverride = true;
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    MissionSpec mission = searchSize ? MissionSpec::searchDemo(searchSize) : teamSize ? MissionSpec::teamDemo(teamSize) : MissionSpec::demo();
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
    if (drop >= 0.0) {
        mission.team.comms.dropRate = drop;
        std::ostringstream n;
        n << mission.name << ", " << std::lround(drop * 100.0) << "% radio loss";
        mission.name = n.str();
    }
    if (energyWh > 0.0) {
        mission.aircraft.energyWh = energyWh;
        std::ostringstream n;
        n << mission.name << ", " << energyWh << " Wh on board";
        mission.name = n.str();
    }
    if (noSeparation) {
        mission.team.separation.enabled = false;
        mission.name += ", no traffic avoidance";
    }
    for (const Fault& f : extraFaults) {
        if (mission.team.active() && (f.vehicle < 1 || f.vehicle > static_cast<int>(mission.team.vehicles.size()))) {
            std::cerr << "--on must name one of the " << mission.team.vehicles.size() << " aircraft\n";
            return 1;
        }
        mission.sim.faults.push_back(f);
        std::ostringstream n;
        n << mission.name << ", ";
        if (mission.team.active()) n << mission.team.vehicles[static_cast<std::size_t>(f.vehicle - 1)].name << " ";
        n << (f.type == Fault::Type::GpsLoss ? "GPS loss" : f.type == Fault::Type::LinkLoss ? "lost link" : "engine out")
          << " at " << f.start << " s";
        if (f.duration > 0.0) n << " for " << f.duration << " s";
        mission.name = n.str();
    }

    if (dump) {
        std::cout << missionToJson(mission) << '\n';
        return 0;
    }

    if (mission.flownByTeam()) {
        TeamSimulation team(mission);
        std::vector<ReplayRecorder> recorders(team.size(), ReplayRecorder(10.0));
        if (!replayPath.empty()) {
            for (std::size_t v = 0; v < team.size(); ++v) {
                team.setObserver(v, [&recorders, v](const Frame& f) { recorders[v].onFrame(f); });
            }
        }
        const TeamResult r = team.run();
        if (!replayPath.empty()) {
            std::ofstream out(replayPath);
            if (!out) {
                std::cerr << "could not open " << replayPath << '\n';
                return 1;
            }
            writeTeamReplay(out, mission, r, recorders);
        }
        std::cout << std::fixed << std::setprecision(1) << mission.name << ": "
                  << (r.success() ? "COMPLETE" : "INCOMPLETE") << " (" << r.outcomeText() << ")\n";
        for (std::size_t v = 0; v < r.vehicles.size(); ++v) {
            int mine = 0;
            for (int by : r.visitedBy) mine += by == static_cast<int>(v);
            std::cout << "  " << std::left << std::setw(10) << r.names[v] << std::right << mine << (mission.search.enabled ? " strips, " : " targets, ")
                      << r.vehicles[v].outcomeText << " at " << r.vehicles[v].time << " s\n";
        }
        const double delivered = r.messagesSent ? 100.0 * static_cast<double>(r.messagesDelivered) / static_cast<double>(r.messagesSent) : 100.0;
        std::cout << "  duplicate visits:  " << r.duplicates << '\n'
                  << "  taken over:        " << r.reallocations << (mission.search.enabled ? " strips\n" : " targets\n");
        if (r.vehicles.size() > 1) std::cout << "  closest approach:  " << r.minSeparation << " m (" << r.separationLosses
                  << " separation losses under " << mission.team.separation.minDistance << " m)\n"
                  << "  radio:             " << r.messagesDelivered << " of " << r.messagesSent << " messages delivered ("
                  << delivered << "%)\n";
        if (!mission.search.enabled) printCamera(r.located);
        else if (r.search.foundAt >= 0.0 && r.located[0].located) std::cout << "  position found:    " << std::hypot(r.search.site.x - r.located[0].truth.x, r.search.site.y - r.located[0].truth.y) << " m off\n";
        if (!replayPath.empty()) std::cout << "  replay written to: " << replayPath << '\n';
        return r.success() ? 0 : 2;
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
              << "  energy left:       " << 100.0 * r.energyLeft << "%\n"
              << "  final position:    E " << s.pos.x << ", N " << s.pos.y << ", alt " << s.pos.z
              << " m\n";
    printCamera(r.located);
    if (!csvPath.empty()) std::cout << "  log written to:    " << csvPath << '\n';
    if (!replayPath.empty()) {
        std::cout << "  replay written to: " << replayPath << '\n';
    }

    return r.missionComplete ? 0 : 2;
}
