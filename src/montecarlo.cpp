#include "lettuce/montecarlo.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <thread>

#include "lettuce/rng.hpp"

namespace lettuce {

namespace {

// Rounds to `decimals` places, the same way in C++ and JavaScript
// (floor(x + 0.5) rather than std::round, which differs for negatives).
double roundTo(double x, double scale) { return std::floor(x * scale + 0.5) / scale; }

double uniform(Rng& r, double lo, double hi) { return lo + (hi - lo) * r.uniform(); }

// Rough flight time of the base mission, to place faults inside the flight.
double estimatedFlightTime(const MissionSpec& m) {
    double t = 0.0;
    Vec3 p = m.startPos;
    for (const Waypoint& w : m.waypoints) {
        t += std::hypot(w.pos.x - p.x, w.pos.y - p.y) / std::max(w.airspeed, 1.0);
        p = w.pos;
    }
    return t;
}

McStats statsOf(std::vector<double> v) {
    McStats s;
    if (v.empty()) return s;
    std::sort(v.begin(), v.end());
    auto rank = [&v](double q) {  // nearest-rank percentile
        const auto i = static_cast<std::size_t>(std::ceil(q * static_cast<double>(v.size())));
        return v[std::min(v.size() - 1, i == 0 ? 0 : i - 1)];
    };
    s.p50 = rank(0.50);
    s.p95 = rank(0.95);
    s.max = v.back();
    return s;
}

std::string fmt(double v, int decimals) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(decimals) << v;
    return o.str();
}

}  // namespace

MissionSpec disperse(const MissionSpec& base, const Dispersions& d, std::uint32_t seed, int index,
                     McRunInfo* infoOut) {
    // Per-run generator: run i is the same mission however many runs there are.
    Rng r(seed ^ (static_cast<std::uint32_t>(index) * 0x9E3779B1u));
    McRunInfo info;
    info.index = index;

    // Every value is drawn every time, in this order, so the JavaScript
    // mirror stays in step whichever branches are taken.
    const double maxWind = std::min(d.maxWind, 0.8 * base.startSpeed);
    info.windSpeed = roundTo(uniform(r, 0.0, maxWind), 100.0);
    info.windFromDeg = roundTo(uniform(r, 0.0, 360.0), 10.0);
    info.gustSigma = roundTo(uniform(r, 0.0, d.maxGust), 100.0);
    info.sensorSeed = r.nextU32();
    info.headingBiasDeg = roundTo(uniform(r, -d.headingBiasDeg, d.headingBiasDeg), 100.0);
    info.baroBias = roundTo(uniform(r, -d.baroBias, d.baroBias), 100.0);
    info.massFactor = roundTo(uniform(r, 1.0 - d.massSpread, 1.0 + d.massSpread), 1000.0);
    info.dragFactor = roundTo(uniform(r, 1.0 - d.dragSpread, 1.0 + d.dragSpread), 1000.0);
    info.thrustFactor = roundTo(uniform(r, 1.0 - d.thrustSpread, 1.0 + d.thrustSpread), 1000.0);
    const double faultRoll = r.uniform();
    const double typeRoll = r.uniform();
    const double startRoll = r.uniform();
    const double durRoll = r.uniform();
    const double durValue = r.uniform();

    info.hasFault = faultRoll < d.faultProbability;
    if (info.hasFault) {
        const double latest = std::max(30.0, 0.8 * estimatedFlightTime(base));
        info.fault.start = roundTo(20.0 + (latest - 20.0) * startRoll, 10.0);
        if (typeRoll < 1.0 / 3.0) {
            info.fault.type = Fault::Type::GpsLoss;
            info.fault.duration = durRoll < 0.25 ? 0.0 : roundTo(5.0 + 40.0 * durValue, 10.0);
        } else if (typeRoll < 2.0 / 3.0) {
            info.fault.type = Fault::Type::LinkLoss;
            info.fault.duration = durRoll < 0.3 ? 0.0 : roundTo(2.0 + 23.0 * durValue, 10.0);
        } else {
            info.fault.type = Fault::Type::EngineOut;
            info.fault.duration = 0.0;
        }
    }

    MissionSpec m = base;
    m.name = base.name + " #" + std::to_string(index);
    m.windSpeed = info.windSpeed;
    m.windFromDeg = info.windFromDeg;
    m.sim.environment.gustSigma = info.gustSigma;
    m.sim.sensors.seed = info.sensorSeed;
    m.sim.sensors.headingBiasDeg = info.headingBiasDeg;
    m.sim.sensors.baroBias = info.baroBias;
    // The true aircraft varies; the autopilot keeps believing the nominal one.
    m.hasAssumedModel = true;
    m.assumedMassKg = base.aircraft.massKg;
    m.assumedMaxThrustN = base.aircraft.maxThrustN;
    m.assumedDragCoeff = base.aircraft.dragCoeff;
    m.aircraft.massKg = roundTo(base.aircraft.massKg * info.massFactor, 1000.0);
    m.aircraft.dragCoeff = roundTo(base.aircraft.dragCoeff * info.dragFactor, 100000.0);
    m.aircraft.maxThrustN = roundTo(base.aircraft.maxThrustN * info.thrustFactor, 1000.0);
    if (info.hasFault) m.sim.faults.push_back(info.fault);

    if (infoOut) *infoOut = info;
    return m;
}

const char* mcOutcome(const SimResult& r) {
    if (r.outcome == Outcome::ForcedLanding) {
        return r.outcomeText.rfind("Glided home", 0) == 0 ? "glidedHome" : "forcedLanding";
    }
    return outcomeName(r.outcome);
}

McReport runMonteCarlo(const MissionSpec& base, const McConfig& cfg) {
    McReport rep;
    rep.config = cfg;
    rep.runs.resize(static_cast<std::size_t>(std::max(0, cfg.runs)));

    // Runs are independent, so they can fly in parallel; results land in
    // their own slots, so the report doesn't depend on the thread count.
    std::atomic<int> next{0};
    auto worker = [&] {
        for (int i = next++; i < cfg.runs; i = next++) {
            McRun& out = rep.runs[static_cast<std::size_t>(i)];
            const MissionSpec m = disperse(base, cfg.dispersions, cfg.seed, i, &out.info);
            Simulation sim = buildSimulation(m);
            const SimResult r = sim.run();
            out.outcome = mcOutcome(r);
            out.time = r.time;
            out.rmsCrossTrack = r.rmsCrossTrack;
            out.maxCrossTrack = r.maxCrossTrack;
            out.maxEstError = r.maxEstError;
            out.navCoverage = r.navCoverage();
            out.waypointsReached = r.waypointsReached;
        }
    };
    int threads = cfg.threads > 0 ? cfg.threads : static_cast<int>(std::thread::hardware_concurrency());
    threads = std::max(1, std::min(threads, cfg.runs));
    std::vector<std::thread> pool;
    for (int t = 1; t < threads; ++t) pool.emplace_back(worker);
    worker();
    for (std::thread& t : pool) t.join();

    // Aggregate.
    std::vector<double> rms, maxXte, navErr, times;
    int cleanDone = 0, faultedSafe = 0;
    double covSum = 0.0;
    rep.minNavCoverage = 1.0;
    for (const McRun& r : rep.runs) {
        const bool safe = r.outcome != "crashed" && r.outcome != "timeLimit";
        if (r.info.hasFault) {
            ++rep.faultedRuns;
            if (safe) ++faultedSafe;
        } else {
            ++rep.cleanRuns;
            if (r.outcome == "complete") ++cleanDone;
            rms.push_back(r.rmsCrossTrack);
            maxXte.push_back(r.maxCrossTrack);
            navErr.push_back(r.maxEstError);
            times.push_back(r.time);
        }
        covSum += r.navCoverage;
        rep.minNavCoverage = std::min(rep.minNavCoverage, r.navCoverage);
    }
    rep.cleanCompletion = rep.cleanRuns ? static_cast<double>(cleanDone) / rep.cleanRuns : 1.0;
    rep.faultedSafe = rep.faultedRuns ? static_cast<double>(faultedSafe) / rep.faultedRuns : 1.0;
    rep.meanNavCoverage = rep.runs.empty() ? 1.0 : covSum / static_cast<double>(rep.runs.size());
    rep.rmsCrossTrack = statsOf(rms);
    rep.maxCrossTrack = statsOf(maxXte);
    rep.navError = statsOf(navErr);
    rep.flightTime = statsOf(times);

    const McGates& g = cfg.gates;
    const bool sensors = base.sim.sensors.enabled;
    rep.gates = {
        {"Clean runs complete the mission", rep.cleanCompletion, ">= " + fmt(g.minCleanCompletion * 100, 0) + "%",
         rep.cleanCompletion >= g.minCleanCompletion},
        {"Runs with a fault end safely", rep.faultedSafe, ">= " + fmt(g.minFaultedSafe * 100, 0) + "%",
         rep.faultedSafe >= g.minFaultedSafe},
        {"Off route, RMS (95th percentile)", rep.rmsCrossTrack.p95, "<= " + fmt(g.maxRmsCrossTrackP95, 0) + " m",
         rep.rmsCrossTrack.p95 <= g.maxRmsCrossTrackP95},
    };
    if (sensors) {
        rep.gates.push_back({"Worst position error (95th percentile)", rep.navError.p95,
                             "<= " + fmt(g.maxNavErrorP95, 0) + " m", rep.navError.p95 <= g.maxNavErrorP95});
        rep.gates.push_back({"Time inside the EKF's 95% bound", rep.meanNavCoverage,
                             fmt(g.minNavCoverage * 100, 0) + "-" + fmt(g.maxNavCoverage * 100, 1) + "%",
                             rep.meanNavCoverage >= g.minNavCoverage && rep.meanNavCoverage <= g.maxNavCoverage});
    }
    rep.passed = std::all_of(rep.gates.begin(), rep.gates.end(), [](const McGateResult& x) { return x.pass; });
    return rep;
}

void writeMcReport(std::ostream& out, const McReport& rep, const MissionSpec& base) {
    const Dispersions& d = rep.config.dispersions;
    auto stats = [](const McStats& s) {
        return "{\"p50\": " + fmt(s.p50, 2) + ", \"p95\": " + fmt(s.p95, 2) + ", \"max\": " + fmt(s.max, 2) + "}";
    };
    std::map<std::string, int> outcomes;
    for (const McRun& r : rep.runs) ++outcomes[r.outcome];

    out << "{\n  \"format\": \"lettuce/montecarlo@1\",\n";
    out << "  \"engine\": \"cpp\",\n";
    out << "  \"seed\": " << rep.config.seed << ",\n  \"runs\": " << rep.runs.size() << ",\n";
    out << "  \"dispersions\": {\"maxWind\": " << d.maxWind << ", \"maxGust\": " << d.maxGust
        << ", \"headingBiasDeg\": " << d.headingBiasDeg << ", \"baroBias\": " << d.baroBias
        << ", \"massSpread\": " << d.massSpread << ", \"dragSpread\": " << d.dragSpread
        << ", \"thrustSpread\": " << d.thrustSpread << ", \"faultProbability\": " << d.faultProbability << "},\n";
    out << "  \"baseMission\": " << missionToJson(base, 0) << ",\n";
    out << "  \"summary\": {\"cleanRuns\": " << rep.cleanRuns << ", \"faultedRuns\": " << rep.faultedRuns
        << ", \"cleanCompletion\": " << fmt(rep.cleanCompletion, 4) << ", \"faultedSafe\": " << fmt(rep.faultedSafe, 4)
        << ", \"meanNavCoverage\": " << fmt(rep.meanNavCoverage, 4) << ", \"minNavCoverage\": " << fmt(rep.minNavCoverage, 4)
        << ",\n    \"rmsCrossTrack\": " << stats(rep.rmsCrossTrack) << ", \"maxCrossTrack\": " << stats(rep.maxCrossTrack)
        << ",\n    \"navError\": " << stats(rep.navError) << ", \"flightTime\": " << stats(rep.flightTime)
        << ",\n    \"outcomes\": {";
    bool first = true;
    for (const auto& [k, v] : outcomes) {
        out << (first ? "" : ", ") << "\"" << k << "\": " << v;
        first = false;
    }
    out << "}},\n";
    out << "  \"gates\": [";
    for (std::size_t i = 0; i < rep.gates.size(); ++i) {
        const McGateResult& g = rep.gates[i];
        out << (i ? ", " : "") << "{\"name\": \"" << g.name << "\", \"value\": " << fmt(g.value, 4)
            << ", \"limit\": \"" << g.limit << "\", \"pass\": " << (g.pass ? "true" : "false") << "}";
    }
    out << "],\n  \"passed\": " << (rep.passed ? "true" : "false") << ",\n";
    out << "  \"fields\": [\"run\", \"windSpeed\", \"windFromDeg\", \"gustSigma\", \"headingBiasDeg\", \"baroBias\", "
           "\"massFactor\", \"dragFactor\", \"thrustFactor\", \"fault\", \"faultStart\", \"faultDuration\", "
           "\"outcome\", \"time\", \"rmsCrossTrack\", \"maxCrossTrack\", \"maxEstError\", \"navCoverage\", \"waypointsReached\"],\n";
    out << "  \"rows\": [\n";
    for (std::size_t i = 0; i < rep.runs.size(); ++i) {
        const McRun& r = rep.runs[i];
        const McRunInfo& in = r.info;
        out << "    [" << in.index << ", " << fmt(in.windSpeed, 2) << ", " << fmt(in.windFromDeg, 1) << ", "
            << fmt(in.gustSigma, 2) << ", " << fmt(in.headingBiasDeg, 2) << ", " << fmt(in.baroBias, 2) << ", "
            << fmt(in.massFactor, 3) << ", " << fmt(in.dragFactor, 3) << ", " << fmt(in.thrustFactor, 3) << ", "
            << (in.hasFault ? "\"" + std::string(faultTypeName(in.fault.type)) + "\"" : "null") << ", "
            << fmt(in.hasFault ? in.fault.start : 0.0, 1) << ", " << fmt(in.hasFault ? in.fault.duration : 0.0, 1)
            << ", \"" << r.outcome << "\", " << fmt(r.time, 2) << ", " << fmt(r.rmsCrossTrack, 2) << ", "
            << fmt(r.maxCrossTrack, 2) << ", " << fmt(r.maxEstError, 2) << ", " << fmt(r.navCoverage, 4) << ", "
            << r.waypointsReached << "]" << (i + 1 < rep.runs.size() ? ",\n" : "\n");
    }
    out << "  ]\n}\n";
}

void printMcSummary(std::ostream& out, const McReport& rep, const MissionSpec& base) {
    std::map<std::string, int> outcomes;
    for (const McRun& r : rep.runs) ++outcomes[r.outcome];
    out << "Monte Carlo: " << base.name << ", " << rep.runs.size() << " runs, seed " << rep.config.seed << "\n"
        << "  clean runs " << rep.cleanRuns << ", runs with a fault " << rep.faultedRuns << "\n  outcomes:";
    for (const auto& [k, v] : outcomes) out << "  " << k << " " << v;
    out << "\n  off route RMS   p50 " << fmt(rep.rmsCrossTrack.p50, 1) << " m, p95 " << fmt(rep.rmsCrossTrack.p95, 1)
        << " m, max " << fmt(rep.rmsCrossTrack.max, 1) << " m (clean runs)\n"
        << "  off route worst p50 " << fmt(rep.maxCrossTrack.p50, 1) << " m, p95 " << fmt(rep.maxCrossTrack.p95, 1)
        << " m, max " << fmt(rep.maxCrossTrack.max, 1) << " m\n"
        << "  position error  p50 " << fmt(rep.navError.p50, 1) << " m, p95 " << fmt(rep.navError.p95, 1)
        << " m, max " << fmt(rep.navError.max, 1) << " m\n"
        << "  inside EKF 95% bound: mean " << fmt(rep.meanNavCoverage * 100, 1) << "%, lowest run "
        << fmt(rep.minNavCoverage * 100, 1) << "%\n\n  gates:\n";
    for (const McGateResult& g : rep.gates) {
        const bool pct = g.limit.find('%') != std::string::npos;
        out << "    " << (g.pass ? "PASS" : "FAIL") << "  " << std::left << std::setw(40) << g.name << std::right
            << (pct ? fmt(g.value * 100, 1) + "%" : fmt(g.value, 1) + " m") << "  (" << g.limit << ")\n";
    }
    out << "\n  " << (rep.passed ? "All gates passed" : "Some gates FAILED") << "\n";
}

}  // namespace lettuce
