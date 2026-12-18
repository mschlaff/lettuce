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

namespace {

void writeConfig(std::ostream& out, const MissionSpec& mission) {
    const Vec3 wind = mission.windVector();
    const SimConfig& cfg = mission.sim;
    const AircraftParams& params = mission.aircraft;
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
}

void writeResult(std::ostream& out, const SimResult& result) {
    out << std::setprecision(2);
    out << "{\"complete\": " << (result.missionComplete ? "true" : "false")
        << ", \"outcome\": \"" << outcomeName(result.outcome) << "\""
        << ", \"outcomeText\": \"" << jsonEscape(result.outcomeText) << "\""
        << ", \"time\": " << result.time << ", \"waypointsReached\": " << result.waypointsReached
        << ", \"minAltitude\": " << result.minAltitude << ", \"maxBankDeg\": " << result.maxBankDeg
        << ", \"maxEstError\": " << result.maxEstError << ", \"maxCrossTrack\": " << result.maxCrossTrack
        << ", \"rmsCrossTrack\": " << result.rmsCrossTrack
        << ", \"navCoverage\": " << std::setprecision(4) << result.navCoverage()
        << ", \"energyLeft\": " << result.energyLeft << std::setprecision(2) << "}";
}

void writeWaypoints(std::ostream& out, const std::vector<Waypoint>& wps) {
    out << "  \"waypoints\": [";
    for (std::size_t i = 0; i < wps.size(); ++i) {
        out << (i ? ", " : "") << "{\"e\": " << wps[i].pos.x << ", \"n\": " << wps[i].pos.y
            << ", \"alt\": " << wps[i].pos.z << ", \"speed\": " << wps[i].airspeed << "}";
    }
    out << "],\n";
}

// Camera config and what was found, one entry per target.
void writeCamera(std::ostream& out, const MissionSpec& mission, const std::vector<LocatedTarget>& located) {
    const CameraConfig& cc = mission.sim.camera;
    out << std::setprecision(2);
    out << "  \"camera\": {\"enabled\": " << (cc.enabled ? "true" : "false") << ", \"widthPx\": " << cc.widthPx
        << ", \"heightPx\": " << cc.heightPx << ", \"hfovDeg\": " << cc.hfovDeg << ", \"targets\": [";
    for (std::size_t i = 0; i < located.size(); ++i) {
        const LocatedTarget& l = located[i];
        out << (i ? ", " : "") << "{\"cueE\": " << l.cue.x << ", \"cueN\": " << l.cue.y << ", \"trueE\": " << l.truth.x
            << ", \"trueN\": " << l.truth.y << ", \"cueError\": " << l.cueError << ", \"sightings\": " << l.sightings;
        if (l.located) out << ", \"estE\": " << l.estimate.x << ", \"estN\": " << l.estimate.y << ", \"error\": " << l.error;
        out << "}";
    }
    out << "]},\n";
}

void writeEvents(std::ostream& out, const std::vector<SimEvent>& events) {
    out << "[";
    for (std::size_t i = 0; i < events.size(); ++i) {
        out << (i ? ", " : "") << "{\"t\": " << events[i].time << ", \"kind\": \"" << events[i].kind
            << "\", \"text\": \"" << jsonEscape(events[i].text) << "\"}";
    }
    out << "]";
}

const char* kFields =
    "\"t\", \"e\", \"n\", \"alt\", \"speed\", \"heading\", \"bank\", "
    "\"gamma\", \"throttle\", \"tgtHeading\", \"tgtAlt\", \"tgtSpeed\", \"wp\", "
    "\"estE\", \"estN\", \"estAlt\", \"sigE\", \"sigN\", \"corr\", \"windE\", \"windN\", "
    "\"trueWindE\", \"trueWindN\", \"mode\", \"gps\", \"link\", \"engine\", \"energy\", "
    "\"camPan\", \"camTilt\", \"camAim\", \"camSeen\", \"camRoll\", \"camFov\"";

// Long flights are thinned to at most this many frames per aircraft (every
// k-th frame, plus the last), so a four-hour replay still loads quickly.
constexpr std::size_t kMaxReplayFrames = 10000;

void writeFrames(std::ostream& out, const std::vector<Frame>& all, bool team, const char* indent) {
    std::vector<const Frame*> frames;
    const std::size_t stride = (all.size() + kMaxReplayFrames - 1) / kMaxReplayFrames;
    for (std::size_t i = 0; i < all.size(); ++i) {
        if (stride <= 1 || i % stride == 0 || i + 1 == all.size()) frames.push_back(&all[i]);
    }
    out << "[\n";
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const Frame& f = *frames[i];
        const AircraftState& s = f.state;
        out << indent << "[" << std::setprecision(2) << f.time << ',' << s.pos.x << ',' << s.pos.y << ','
            << s.pos.z << ',' << s.airspeed << ',' << rad2deg(s.heading) << ','
            << rad2deg(s.bank) << ',' << rad2deg(s.gamma) << ',' << std::setprecision(3)
            << f.inputs.throttle << ',' << std::setprecision(2) << rad2deg(f.targets.heading)
            << ',' << f.targets.altitude << ',' << f.targets.airspeed << ',' << f.waypointIndex
            << ',' << f.nav.pos.x << ',' << f.nav.pos.y << ',' << f.nav.pos.z << ',' << f.nav.sigE
            << ',' << f.nav.sigN << ',' << std::setprecision(3) << f.nav.corrEN << std::setprecision(2)
            << ',' << f.nav.windE << ',' << f.nav.windN << ',' << f.wind.x << ',' << f.wind.y
            << ',' << static_cast<int>(f.mode) << ',' << (f.gpsOk ? 1 : 0) << ',' << (f.linkOk ? 1 : 0)
            << ',' << (f.engineOk ? 1 : 0) << ',' << std::setprecision(4) << f.energy << std::setprecision(2)
            << ',' << rad2deg(f.camPan) << ',' << rad2deg(f.camTilt) << ',' << f.camAim << ',' << f.camSeen
            << ',' << rad2deg(f.camRoll) << ',' << f.camFovDeg;
        if (team) out << ',' << f.target << ',' << (f.avoiding ? 1 : 0) << ',' << f.heard;
        out << ']' << (i + 1 < frames.size() ? ",\n" : "\n");
    }
    out << indent << "]";
}

}  // namespace

void ReplayRecorder::write(std::ostream& out, const MissionSpec& mission,
                           const SimResult& result) const {
    out << std::fixed;
    out << "{\n";
    out << "  \"format\": \"lettuce/replay@1\",\n";
    out << "  \"name\": \"" << jsonEscape(mission.name) << "\",\n";
    writeConfig(out, mission);
    out << "  \"result\": ";
    writeResult(out, result);
    out << ",\n";
    out << "  \"mission\": " << missionToJson(mission, 0) << ",\n";
    writeWaypoints(out, mission.waypoints);
    writeCamera(out, mission, result.located);
    out << "  \"events\": ";
    writeEvents(out, result.events);
    out << ",\n";
    out << "  \"fields\": [" << kFields << "],\n";
    out << "  \"frames\": ";
    writeFrames(out, frames_, false, "    ");
    out << "\n}\n";
}

void writeTeamReplay(std::ostream& out, const MissionSpec& mission, const TeamResult& r,
                     const std::vector<ReplayRecorder>& recorders) {
    out << std::fixed;
    out << "{\n";
    out << "  \"format\": \"lettuce/replay@1\",\n";
    out << "  \"kind\": \"team\",\n";
    out << "  \"name\": \"" << jsonEscape(mission.name) << "\",\n";
    writeConfig(out, mission);
    out << std::setprecision(2);
    out << "  \"result\": {\"complete\": " << (r.complete() ? "true" : "false")
        << ", \"success\": " << (r.success() ? "true" : "false")
        << ", \"outcome\": \"" << (r.complete() ? "complete" : "incomplete") << "\""
        << ", \"outcomeText\": \"" << jsonEscape(r.outcomeText()) << "\""
        << ", \"time\": " << r.time << ", \"targets\": " << r.targets << ", \"visited\": " << r.visited
        << ", \"duplicates\": " << r.duplicates << ", \"allVisitedAt\": " << r.allVisitedAt
        << ", \"minSeparation\": " << r.minSeparation << ", \"separationLosses\": " << r.separationLosses
        << ", \"messagesSent\": " << r.messagesSent << ", \"messagesDelivered\": " << r.messagesDelivered
        << ", \"reallocations\": " << r.reallocations << "},\n";
    out << "  \"mission\": " << missionToJson(mission, 0) << ",\n";
    writeWaypoints(out, mission.waypoints);
    writeCamera(out, mission, r.located);
    out << "  \"targets\": [";
    for (std::size_t i = 0; i < r.visitedAt.size(); ++i) {
        out << (i ? ", " : "") << "{\"visitedAt\": " << r.visitedAt[i] << ", \"by\": " << r.visitedBy[i] << "}";
    }
    out << "],\n";
    if (r.searchSpec.enabled) {
        const SearchResult& s = r.search;
        out << "  \"search\": {\"subject\": \"" << r.searchSpec.subject << "\", \"foundAt\": " << s.foundAt
            << ", \"foundBy\": " << s.foundBy << ", \"siteE\": " << s.site.x << ", \"siteN\": " << s.site.y << ", \"strips\": [";
        for (std::size_t i = 0; i < s.strips.size(); ++i) {
            const Strip& q = s.strips[i];
            out << (i ? ", " : "") << "[" << q.a.x << ", " << q.a.y << ", " << q.b.x << ", " << q.b.y << "]";
        }
        out << "], \"woods\": [";
        for (std::size_t i = 0; i < s.scene.woods.size(); ++i) {
            const Wood& w = s.scene.woods[i];
            out << (i ? ", " : "") << "[" << w.e << ", " << w.n << ", " << w.r << "]";
        }
        out << "], \"ruledOut\": [";
        for (std::size_t i = 0; i < s.ruledOut.size(); ++i) {
            const RuledOut& q = s.ruledOut[i];
            out << (i ? ", " : "") << "{\"t\": " << q.time << ", \"by\": " << q.by << ", \"e\": " << q.pos.x << ", \"n\": " << q.pos.y << "}";
        }
        out << "], \"mistaken\": " << (s.mistaken ? "true" : "false") << ", \"drops\": [";
        for (std::size_t i = 0; i < s.drops.size(); ++i) {
            const SupplyDrop& d = s.drops[i];
            out << (i ? ", " : "") << "{\"by\": " << d.by << ", \"releasedAt\": " << d.releasedAt << ", \"landedAt\": " << d.landedAt
                << ", \"miss\": " << d.miss << ", \"path\": [";
            for (std::size_t k = 0; k < d.path.size(); ++k) {
                const Vec3& p = d.path[k].second;
                out << (k ? ", " : "") << "[" << d.path[k].first << ", " << p.x << ", " << p.y << ", " << p.z << "]";
            }
            out << "]}";
        }
        out << "]},\n";
    }
    out << "  \"fields\": [" << kFields << ", \"target\", \"avoid\", \"heard\"],\n";
    out << "  \"vehicles\": [\n";
    for (std::size_t v = 0; v < r.vehicles.size(); ++v) {
        out << "    {\"name\": \"" << jsonEscape(r.names[v]) << "\", \"result\": ";
        writeResult(out, r.vehicles[v]);
        out << ",\n     \"events\": ";
        writeEvents(out, r.vehicles[v].events);
        out << ",\n     \"frames\": ";
        writeFrames(out, recorders[v].frames(), true, "      ");
        out << "}" << (v + 1 < r.vehicles.size() ? ",\n" : "\n");
    }
    out << "  ]\n}\n";
}

}  // namespace lettuce
