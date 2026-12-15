#include "lettuce/replay.hpp"

#include <iomanip>
#include <sstream>

namespace lettuce {

namespace {

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            default: out += c;
        }
    }
    return out;
}

}  // namespace

void ReplayRecorder::onFrame(const Frame& f) {
    if (f.time + 1e-9 >= nextSampleTime_) {
        frames_.push_back(f);
        nextSampleTime_ += period_;
    }
}

void ReplayRecorder::write(std::ostream& out, const MissionSpec& mission,
                           const SimResult& result) const {
    const std::string& name = mission.name;
    const std::vector<Waypoint>& wps = mission.waypoints;
    const Vec3 wind = mission.windVector();
    const SimConfig& cfg = mission.sim;
    const AircraftParams& params = mission.aircraft;
    const std::vector<SimEvent>& events = result.events;

    out << std::fixed;
    out << "{\n";
    out << "  \"format\": \"lettuce/replay@1\",\n";
    out << "  \"name\": \"" << jsonEscape(name) << "\",\n";
    out << std::setprecision(4);
    out << "  \"config\": {\"physicsHz\": " << 1.0 / cfg.physicsDt
        << ", \"controlHz\": " << 1.0 / (cfg.physicsDt * cfg.controlDivider)
        << ", \"integrator\": \"" << (cfg.integrator == Integrator::RK4 ? "RK4" : "Euler") << "\""
        << ", \"wind\": [" << wind.x << ", " << wind.y << "]"
        << ", \"maxBankDeg\": " << rad2deg(params.maxBankRad)
        << ", \"maxGammaDeg\": " << rad2deg(params.maxGammaRad)
        << ", \"sensors\": " << (cfg.sensors.enabled ? "true" : "false")
        << ", \"pathFollowing\": " << (mission.guidance.pathFollowing ? "true" : "false")
        << ", \"gustSigma\": " << cfg.environment.gustSigma << "},\n";

    out << std::setprecision(2);
    out << "  \"result\": {\"complete\": " << (result.missionComplete ? "true" : "false")
        << ", \"outcome\": \"" << outcomeName(result.outcome) << "\""
        << ", \"outcomeText\": \"" << jsonEscape(result.outcomeText) << "\""
        << ", \"time\": " << result.time << ", \"waypointsReached\": " << result.waypointsReached
        << ", \"minAltitude\": " << result.minAltitude << ", \"maxBankDeg\": " << result.maxBankDeg
        << ", \"maxEstError\": " << result.maxEstError << ", \"maxCrossTrack\": " << result.maxCrossTrack
        << ", \"rmsCrossTrack\": " << result.rmsCrossTrack
        << ", \"navCoverage\": " << std::setprecision(4) << result.navCoverage() << std::setprecision(2)
        << "},\n";

    out << "  \"mission\": " << missionToJson(mission, 0) << ",\n";

    out << "  \"waypoints\": [";
    for (std::size_t i = 0; i < wps.size(); ++i) {
        out << (i ? ", " : "") << "{\"e\": " << wps[i].pos.x << ", \"n\": " << wps[i].pos.y
            << ", \"alt\": " << wps[i].pos.z << ", \"speed\": " << wps[i].airspeed << "}";
    }
    out << "],\n";

    out << "  \"events\": [";
    for (std::size_t i = 0; i < events.size(); ++i) {
        out << (i ? ", " : "") << "{\"t\": " << events[i].time << ", \"kind\": \""
            << events[i].kind << "\", \"text\": \"" << jsonEscape(events[i].text) << "\"}";
    }
    out << "],\n";

    out << "  \"fields\": [\"t\", \"e\", \"n\", \"alt\", \"speed\", \"heading\", \"bank\", "
           "\"gamma\", \"throttle\", \"tgtHeading\", \"tgtAlt\", \"tgtSpeed\", \"wp\", "
           "\"estE\", \"estN\", \"estAlt\", \"sigE\", \"sigN\", \"corr\", \"windE\", \"windN\", "
           "\"trueWindE\", \"trueWindN\", \"mode\", \"gps\", \"link\", \"engine\"],\n";
    out << "  \"frames\": [\n";
    for (std::size_t i = 0; i < frames_.size(); ++i) {
        const Frame& f = frames_[i];
        const AircraftState& s = f.state;
        out << "    [" << std::setprecision(2) << f.time << ',' << s.pos.x << ',' << s.pos.y << ','
            << s.pos.z << ',' << s.airspeed << ',' << rad2deg(s.heading) << ','
            << rad2deg(s.bank) << ',' << rad2deg(s.gamma) << ',' << std::setprecision(3)
            << f.inputs.throttle << ',' << std::setprecision(2) << rad2deg(f.targets.heading)
            << ',' << f.targets.altitude << ',' << f.targets.airspeed << ',' << f.waypointIndex
            << ',' << f.nav.pos.x << ',' << f.nav.pos.y << ',' << f.nav.pos.z << ',' << f.nav.sigE
            << ',' << f.nav.sigN << ',' << std::setprecision(3) << f.nav.corrEN << std::setprecision(2)
            << ',' << f.nav.windE << ',' << f.nav.windN << ',' << f.wind.x << ',' << f.wind.y
            << ',' << static_cast<int>(f.mode) << ',' << (f.gpsOk ? 1 : 0) << ',' << (f.linkOk ? 1 : 0)
            << ',' << (f.engineOk ? 1 : 0)
            << ']' << (i + 1 < frames_.size() ? ",\n" : "\n");
    }
    out << "  ]\n}\n";
}

}  // namespace lettuce
