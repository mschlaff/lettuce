#include "lettuce/team.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lettuce {

namespace {

// Horizontal distance. Written out (not std::hypot) so the browser engine,
// which uses the same expression, gets bit-identical results and makes the
// same auction decisions.
double dist2(const Vec3& a, const Vec3& b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    return std::sqrt(dx * dx + dy * dy);
}

std::string targetName(int task) { return "T" + std::to_string(task + 1); }

// "strips 1, 3 and 2"
std::string listStrips(const std::vector<int>& tasks) {
    std::string s = tasks.size() == 1 ? "strip " : "strips ";
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        if (i) s += i + 1 == tasks.size() ? " and " : ", ";
        s += std::to_string(tasks[i] + 1);
    }
    return s;
}

std::string clock(double t) {
    const long s = std::lround(t);
    return std::to_string(s / 60) + ":" + (s % 60 < 10 ? "0" : "") + std::to_string(s % 60);
}

std::string listTargets(const std::vector<int>& tasks) {
    std::string s;
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        if (i) s += i + 1 == tasks.size() ? " and " : ", ";
        s += targetName(tasks[i]);
    }
    return s;
}

bool contains(const std::vector<int>& v, int x) { return std::find(v.begin(), v.end(), x) != v.end(); }

// What one aircraft knows about a teammate, from its last message.
struct Peer {
    double heard = 0.0;      // s, time of the last message (launch briefing counts as t = 0)
    double lastRx = -1e9;    // s, last message actually received over the radio
    Vec3 pos;                // estimated position it reported
    double velE = 0.0, velN = 0.0, velU = 0.0;
    int mode = 0;            // FlightMode
    bool available = true;   // still working on targets
    bool airborne = true;
    std::vector<int> plan;
    // When it should have finished its whole plan, worked out from its last
    // message. Until then a silent teammate's targets stay its own.
    double planDue = 0.0;
    bool active = true;      // heard recently and still working on targets (can bid in auctions)
    bool silentLogged = false, stoppedLogged = false;
    bool claims = false;     // search: it is making the supply drop
};

// A teammate that goes quiet because it may have flown out of radio range is
// assumed to carry on with its last plan. Its targets are only re-auctioned
// once it is well overdue for finishing that plan: kOverdueFactor times the
// time the whole plan needs at cruise speed, plus kOverdueGraceS. (It may
// well have finished and simply be out of range: then the others go and check
// its targets, and stop as soon as they hear from it.) A teammate that goes
// quiet while it must still be within range has a radio problem, and its own
// lost-link failsafe will send it home, so its targets are shared out at once.
constexpr double kOverdueFactor = 1.5;
constexpr double kOverdueGraceS = 60.0;

struct Message {
    Vec3 pos;
    double velE = 0.0, velN = 0.0, velU = 0.0;
    int mode = 0;
    bool available = true;
    bool airborne = true;
    std::vector<int> plan;
    std::vector<char> done;
    bool found = false, delivered = false, claims = false;  // search
    Vec3 site;
    std::vector<Vec3> ruledOut;
};

}  // namespace

bool TeamResult::success() const {
    if (!complete()) return false;
    for (const SimResult& r : vehicles) {
        if (r.outcome == Outcome::Crashed || r.outcome == Outcome::TimeLimit) return false;
    }
    return true;
}

std::string TeamResult::outcomeText() const {
    if (searchSpec.enabled) {
        const std::string who = searchSpec.subject == "campsite" ? "Campsite" : "Hiker";
        if (search.foundAt < 0.0) {
            return who + " not found: searched " + std::to_string(visited) + " of " + std::to_string(targets) + " strips";
        }
        if (search.mistaken) {
            return "Fooled by a lookalike at " + clock(search.foundAt) + ": " + (searchSpec.subject == "campsite" ? "campsite" : "hiker") + " not found";
        }
        const std::string found = who + " found at " + clock(search.foundAt);
        if (!search.delivered()) return found + ", but no supplies delivered";
        const SupplyDrop& d = search.drops.front();
        return found + ", supplies landed " + std::to_string(std::lround(d.miss)) + " m away at " + clock(d.landedAt);
    }
    if (allVisited()) return "All " + std::to_string(targets) + " targets visited by " + clock(allVisitedAt);
    return std::to_string(visited) + " of " + std::to_string(targets) + " targets visited";
}

double planLength(const Bidder& b, const std::vector<Vec3>& tp) {
    double len = 0.0;
    Vec3 at = b.start;
    for (int t : b.plan) {
        len += dist2(at, tp[t]);
        at = tp[t];
    }
    return len + dist2(at, b.home);
}

namespace {
// May bidder b hold this target, given the assignments in `pins`?
bool allowed(const std::vector<Bidder>& bs, std::size_t b, int task, const std::vector<int>& pins) {
    if (pins.empty()) return true;
    const int pin = pins[static_cast<std::size_t>(task)];
    if (pin < 0 || bs[b].id == pin) return true;
    for (const Bidder& x : bs) {
        if (x.id == pin) return false;   // its aircraft is here: only it may take it
    }
    return true;
}
bool allAllowed(const std::vector<Bidder>& bs, std::size_t b, const std::vector<int>& plan, const std::vector<int>& pins) {
    for (int task : plan) {
        if (!allowed(bs, b, task, pins)) return false;
    }
    return true;
}
}  // namespace

void auctionTasks(std::vector<Bidder>& bidders, const std::vector<int>& tasksIn,
                  const std::vector<Vec3>& tp, const std::vector<int>& pins) {
    std::vector<int> tasks = tasksIn;
    while (!tasks.empty() && !bidders.empty()) {
        double bestLen = std::numeric_limits<double>::infinity(), bestMarg = bestLen;
        std::size_t ba = 0, bt = 0, bp = 0;
        for (std::size_t a = 0; a < bidders.size(); ++a) {
            const Bidder& b = bidders[a];
            const double base = planLength(b, tp);
            for (std::size_t ti = 0; ti < tasks.size(); ++ti) {
                if (!allowed(bidders, a, tasks[ti], pins)) continue;
                const Vec3& x = tp[tasks[ti]];
                for (std::size_t pos = 0; pos <= b.plan.size(); ++pos) {
                    const Vec3& prev = pos == 0 ? b.start : tp[b.plan[pos - 1]];
                    const Vec3& next = pos == b.plan.size() ? b.home : tp[b.plan[pos]];
                    const double marg = dist2(prev, x) + dist2(x, next) - dist2(prev, next);
                    const double len = base + marg;
                    if (len < bestLen || (len == bestLen && marg < bestMarg)) {
                        bestLen = len;
                        bestMarg = marg;
                        ba = a;
                        bt = ti;
                        bp = pos;
                    }
                }
            }
        }
        if (bestLen == std::numeric_limits<double>::infinity()) break;   // nobody may take what's left
        std::vector<int>& plan = bidders[ba].plan;
        plan.insert(plan.begin() + static_cast<long>(bp), tasks[bt]);
        tasks.erase(tasks.begin() + static_cast<long>(bt));
    }
}

namespace {

// improvePlans minimises
//   longest route + kTotalWeight * total distance
//                 + kCrossWeight * crossings * (average leg length)
// Mostly the mission's finishing time, then efficiency, and each place where
// routes cross costs about half a leg; and the longest route may never grow
// by more than kMaxLongestGrowth. Tuned on 400 random problems, with and
// without assigned targets: against greedy insertion alone, crossings
// 229 -> 2 and the longest route 6% shorter on average.
constexpr double kTotalWeight = 0.25;
constexpr double kCrossWeight = 0.5;

constexpr double kMaxLongestGrowth = 1.05;
constexpr double kMinGain = 1e-6;      // m; ignore improvements smaller than this

int countCrossingsImpl(const std::vector<Bidder>& bs, const std::vector<Vec3>& tp);
double objective(const std::vector<Bidder>& bs, const std::vector<Vec3>& tp, double maxLongest) {
    double longest = 0.0, total = 0.0;
    std::size_t legs = 0;
    for (const Bidder& b : bs) {
        const double len = planLength(b, tp);
        longest = std::max(longest, len);
        total += len;
        legs += b.plan.size() + 1;
    }
    if (longest > maxLongest) return std::numeric_limits<double>::infinity();
    double j = longest + kTotalWeight * total;
    if (legs > 0) j += kCrossWeight * countCrossingsImpl(bs, tp) * total / static_cast<double>(legs);
    return j;
}

}  // namespace

void improveRoute(Bidder& b, const std::vector<Vec3>& tp) {
    std::vector<int>& plan = b.plan;
    for (bool better = true; better;) {
        better = false;
        double best = planLength(b, tp);
        // 2-opt: reverse a stretch of the route.
        for (std::size_t i = 0; i + 1 < plan.size(); ++i) {
            for (std::size_t j = i + 1; j < plan.size(); ++j) {
                std::reverse(plan.begin() + static_cast<long>(i), plan.begin() + static_cast<long>(j) + 1);
                const double len = planLength(b, tp);
                if (len < best - kMinGain) {
                    best = len;
                    better = true;
                } else {
                    std::reverse(plan.begin() + static_cast<long>(i), plan.begin() + static_cast<long>(j) + 1);
                }
            }
        }
        // Move one target somewhere else in the route.
        for (std::size_t i = 0; i < plan.size(); ++i) {
            for (std::size_t j = 0; j < plan.size(); ++j) {
                if (i == j) continue;
                const int task = plan[i];
                plan.erase(plan.begin() + static_cast<long>(i));
                plan.insert(plan.begin() + static_cast<long>(j), task);
                const double len = planLength(b, tp);
                if (len < best - kMinGain) {
                    best = len;
                    better = true;
                } else {
                    plan.erase(plan.begin() + static_cast<long>(j));
                    plan.insert(plan.begin() + static_cast<long>(i), task);
                }
            }
        }
    }
}

// Order to fly search strips in: every other one going away, the rest coming
// back, so each turn is two strips wide. Neighbouring strips are closer
// together than the aircraft can turn.
std::vector<int> sweepOrder(std::vector<int> plan, const Vec3& from, const std::vector<Vec3>& tp) {
    std::sort(plan.begin(), plan.end());
    if (plan.empty()) return plan;
    if (dist2(from, tp[static_cast<std::size_t>(plan.back())]) < dist2(from, tp[static_cast<std::size_t>(plan.front())])) {
        std::reverse(plan.begin(), plan.end());
    }
    std::vector<int> out, back;
    for (std::size_t i = 0; i < plan.size(); ++i) (i % 2 ? back : out).push_back(plan[i]);
    out.insert(out.end(), back.rbegin(), back.rend());
    return out;
}

void improvePlans(std::vector<Bidder>& bs, const std::vector<Vec3>& tp, const std::vector<int>& pins) {
    for (Bidder& b : bs) improveRoute(b, tp);
    // Never let the mission's finishing time get noticeably worse to save
    // distance or crossings: the longest route may grow by at most 5%.
    double startLongest = 0.0;
    for (const Bidder& b : bs) startLongest = std::max(startLongest, planLength(b, tp));
    const double maxLongest = startLongest * kMaxLongestGrowth;
    for (int pass = 0; pass < 100; ++pass) {
        bool better = false;
        double best = objective(bs, tp, maxLongest);
        // Move a run of 1-3 consecutive targets (either way round) from one
        // aircraft to another's route. Runs matter: handing over a pair of
        // neighbouring targets can help when moving either alone doesn't.
        for (std::size_t a = 0; a < bs.size() && !better; ++a) {
            for (std::size_t i = 0; i < bs[a].plan.size() && !better; ++i) {
                for (std::size_t len = 1; len <= 3 && i + len <= bs[a].plan.size() && !better; ++len) {
                    const std::vector<int> run(bs[a].plan.begin() + static_cast<long>(i),
                                               bs[a].plan.begin() + static_cast<long>(i + len));
                    for (std::size_t c = 0; c < bs.size() && !better; ++c) {
                        if (c == a || !allAllowed(bs, c, run, pins)) continue;
                        const std::vector<int> pa = bs[a].plan, pc = bs[c].plan;
                        for (int rev = 0; rev < (len > 1 ? 2 : 1) && !better; ++rev) {
                            std::vector<int> moved = run;
                            if (rev) std::reverse(moved.begin(), moved.end());
                            for (std::size_t pos = 0; pos <= pc.size() && !better; ++pos) {
                                bs[a].plan = pa;
                                bs[a].plan.erase(bs[a].plan.begin() + static_cast<long>(i),
                                                 bs[a].plan.begin() + static_cast<long>(i + len));
                                bs[c].plan = pc;
                                bs[c].plan.insert(bs[c].plan.begin() + static_cast<long>(pos), moved.begin(), moved.end());
                                const double j = objective(bs, tp, maxLongest);
                                if (j < best - kMinGain) {
                                    best = j;
                                    better = true;
                                }
                            }
                        }
                        if (!better) {
                            bs[a].plan = pa;
                            bs[c].plan = pc;
                        }
                    }
                }
            }
        }
        // Swap two targets between aircraft.
        for (std::size_t a = 0; a < bs.size() && !better; ++a) {
            for (std::size_t c = a + 1; c < bs.size() && !better; ++c) {
                for (std::size_t i = 0; i < bs[a].plan.size() && !better; ++i) {
                    for (std::size_t k = 0; k < bs[c].plan.size() && !better; ++k) {
                        if (!allowed(bs, c, bs[a].plan[i], pins) || !allowed(bs, a, bs[c].plan[k], pins)) continue;
                        std::swap(bs[a].plan[i], bs[c].plan[k]);
                        const double j = objective(bs, tp, maxLongest);
                        if (j < best - kMinGain) {
                            best = j;
                            better = true;
                        } else {
                            std::swap(bs[a].plan[i], bs[c].plan[k]);
                        }
                    }
                }
            }
        }
        // Exchange the ends of two routes (2-opt between routes): untangles
        // two aircraft whose paths cross.
        for (std::size_t a = 0; a < bs.size() && !better; ++a) {
            for (std::size_t c = a + 1; c < bs.size() && !better; ++c) {
                for (std::size_t i = 0; i <= bs[a].plan.size() && !better; ++i) {
                    for (std::size_t k = 0; k <= bs[c].plan.size() && !better; ++k) {
                        const std::vector<int> pa = bs[a].plan, pc = bs[c].plan;
                        std::vector<int> na(pa.begin(), pa.begin() + static_cast<long>(i));
                        na.insert(na.end(), pc.begin() + static_cast<long>(k), pc.end());
                        std::vector<int> nc(pc.begin(), pc.begin() + static_cast<long>(k));
                        nc.insert(nc.end(), pa.begin() + static_cast<long>(i), pa.end());
                        if (!allAllowed(bs, a, na, pins) || !allAllowed(bs, c, nc, pins)) continue;
                        bs[a].plan = na;
                        bs[c].plan = nc;
                        const double j = objective(bs, tp, maxLongest);
                        if (j < best - kMinGain) {
                            best = j;
                            better = true;
                        } else {
                            bs[a].plan = pa;
                            bs[c].plan = pc;
                        }
                    }
                }
            }
        }
        if (!better) break;
        for (Bidder& b : bs) improveRoute(b, tp);
    }
}

// See team.hpp. An assignment can steer the greedy auction into a start that
// local search can't climb out of (one aircraft ends up with everything), so
// with assignments there is a second start: the unassigned plan, its routes
// given to whichever aircraft keep the most assignments (then the shortest
// longest route), any assigned target still elsewhere handed to its aircraft.
void planTeam(std::vector<Bidder>& bs, const std::vector<Vec3>& tp, const std::vector<int>& pins) {
    std::vector<int> all;
    for (std::size_t t = 0; t < tp.size(); ++t) all.push_back(static_cast<int>(t));
    auctionTasks(bs, all, tp, pins);
    improvePlans(bs, tp, pins);
    if (std::none_of(pins.begin(), pins.end(), [](int p) { return p >= 0; })) return;
    std::vector<Bidder> free;
    for (const Bidder& b : bs) free.push_back({b.start, b.home, {}, b.id});
    auctionTasks(free, all, tp, {});
    improvePlans(free, tp, {});
    const std::size_t n = bs.size();
    std::vector<std::size_t> order(n), bestOrder(n);
    for (std::size_t k = 0; k < n; ++k) order[k] = k;
    bestOrder = order;
    int bestKept = -1;
    double bestLongest = std::numeric_limits<double>::infinity();
    do {
        int kept = 0;
        double longest = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
            const Bidder b{bs[k].start, bs[k].home, free[order[k]].plan, bs[k].id};
            for (int t : b.plan) {
                if (pins[static_cast<std::size_t>(t)] == b.id) ++kept;
            }
            longest = std::max(longest, planLength(b, tp));
        }
        if (kept > bestKept || (kept == bestKept && longest < bestLongest - kMinGain)) {
            bestKept = kept;
            bestLongest = longest;
            bestOrder = order;
        }
    } while (std::next_permutation(order.begin(), order.end()));
    std::vector<Bidder> alt;
    for (std::size_t k = 0; k < n; ++k) alt.push_back({bs[k].start, bs[k].home, free[bestOrder[k]].plan, bs[k].id});
    std::vector<int> loose;
    for (std::size_t k = 0; k < n; ++k) {
        std::vector<int> keep;
        for (int t : alt[k].plan) {
            if (allowed(alt, k, t, pins)) keep.push_back(t);
            else loose.push_back(t);
        }
        alt[k].plan = keep;
    }
    std::sort(loose.begin(), loose.end());
    auctionTasks(alt, loose, tp, pins);
    improvePlans(alt, tp, pins);
    double longestMain = 0.0, longestAlt = 0.0;
    for (const Bidder& b : bs) longestMain = std::max(longestMain, planLength(b, tp));
    for (const Bidder& b : alt) longestAlt = std::max(longestAlt, planLength(b, tp));
    const double cap = std::min(longestMain, longestAlt) * kMaxLongestGrowth;
    if (objective(alt, tp, cap) < objective(bs, tp, cap) - kMinGain) {
        for (std::size_t k = 0; k < n; ++k) bs[k].plan = alt[k].plan;
    }
}

int countCrossings(const std::vector<Bidder>& bs, const std::vector<Vec3>& tp) { return countCrossingsImpl(bs, tp); }
namespace {
int countCrossingsImpl(const std::vector<Bidder>& bs, const std::vector<Vec3>& tp) {
    struct Seg { Vec3 a, b; std::size_t owner, index; };
    std::vector<Seg> segs;
    for (std::size_t k = 0; k < bs.size(); ++k) {
        Vec3 at = bs[k].start;
        std::size_t idx = 0;
        for (int t : bs[k].plan) {
            segs.push_back({at, tp[static_cast<std::size_t>(t)], k, idx++});
            at = tp[static_cast<std::size_t>(t)];
        }
        segs.push_back({at, bs[k].home, k, idx});
    }
    auto cross = [](const Vec3& p, const Vec3& q, const Vec3& r) {
        return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    };
    int n = 0;
    for (std::size_t i = 0; i < segs.size(); ++i) {
        for (std::size_t j = i + 1; j < segs.size(); ++j) {
            const Seg& s = segs[i];
            const Seg& u = segs[j];
            if (s.owner == u.owner && (s.index + 1 == u.index || u.index + 1 == s.index)) continue;  // neighbours share a point
            const double d1 = cross(s.a, s.b, u.a), d2 = cross(s.a, s.b, u.b);
            const double d3 = cross(u.a, u.b, s.a), d4 = cross(u.a, u.b, s.b);
            if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0)) && d1 != 0 && d2 != 0 && d3 != 0 && d4 != 0) ++n;
        }
    }
    return n;
}
}  // namespace

namespace {

struct Agent {
    int id = 0;
    std::string name;
    Simulation sim;
    Vec3 home;
    double homeSpeed = 30.0;
    std::vector<int> plan;
    std::vector<char> done;
    std::vector<Peer> peers;
    std::vector<double> orphanSince;
    std::size_t lastIndex = 0;
    NavState nav;
    bool navValid = false;
    bool avoiding = false;
    double avoidUntil = -1.0;
    double avoidSign = 1.0;   // +1 turning right, -1 left
    double avoidClimb = 0.0;  // m up (+) or down (-) from where giving way started
    double avoidAlt = 0.0;    // m, the altitude that gives
    SimResult result;

    Agent(int i, std::string n, Simulation s) : id(i), name(std::move(n)), sim(std::move(s)) {}

    bool briefed = false;

    // Search missions.
    enum class Job { Sweep, Confirm, Drop };
    Job job = Job::Sweep;
    bool found = false, delivered = false;  // what it knows, first hand or by radio
    bool claims = false;                    // it is the one making the drop
    bool stoodDown = false;                 // it has stopped searching
    Vec3 site;
    int spotted = -1;                         // which of its camera tracks it is checking
    std::vector<Vec3> ruledOut;               // lookalikes, its own and by radio
    double circled = 0.0, lastBearing = 0.0;  // rad, around the spot
    Vec3 wind;                                // estimated, averaged
    Vec3 runFrom, runTo;                      // the supply run

    bool available() const {
        if (sim.finished()) return false;
        const FlightMode m = sim.navigator().mode();
        return m == FlightMode::Mission || m == FlightMode::Hold;
    }
};

}  // namespace

TeamSimulation::TeamSimulation(const MissionSpec& m) : spec_(m) {
    // A search can be flown by one aircraft: a team of one.
    if (spec_.team.vehicles.empty()) spec_.team.vehicles.push_back({"UAV-1", m.startPos, m.startHeadingDeg, m.startSpeed});
    observers_.resize(spec_.team.vehicles.size());
}

void TeamSimulation::setObserver(std::size_t vehicle, FrameObserver obs) {
    if (vehicle < observers_.size()) observers_[vehicle] = std::move(obs);
}

TeamResult TeamSimulation::run() {
    const MissionSpec& m = spec_;
    const TeamSpec& team = m.team;
    const int n = static_cast<int>(team.vehicles.size());
    const bool search = m.search.enabled;
    const std::vector<Strip> strips = search ? searchStrips(m) : std::vector<Strip>{};
    const int nt = static_cast<int>(search ? strips.size() : m.waypoints.size());
    const std::string subject = m.search.subject;
    const CommsConfig& cc = team.comms;
    const SeparationConfig& sep = team.separation;

    std::vector<Vec3> tp;
    std::vector<int> pins;   // aircraft index each target is assigned to, or -1
    if (search) {
        for (const Strip& s : strips) tp.push_back(s.mid);
    } else {
        for (const Waypoint& w : m.waypoints) {
            tp.push_back(w.pos);
            pins.push_back(w.vehicle - 1);
        }
    }
    // Order to fly a set of strips in: the first sweep, then the second.
    auto orderStrips = [&](const std::vector<int>& plan, Vec3 from) {
        std::vector<int> all;
        for (int sweep = 0; sweep < 2; ++sweep) {
            std::vector<int> part;
            for (int t : plan) {
                if (strips[static_cast<std::size_t>(t)].sweep == sweep) part.push_back(t);
            }
            part = sweepOrder(part, from, tp);
            if (!part.empty()) from = tp[static_cast<std::size_t>(part.back())];
            all.insert(all.end(), part.begin(), part.end());
        }
        return all;
    };
    auto list = [search](const std::vector<int>& tasks) { return search ? listStrips(tasks) : listTargets(tasks); };

    TeamResult res;
    res.targets = nt;
    res.searchSpec = m.search;
    res.search.strips = strips;
    res.visitedAt.assign(static_cast<std::size_t>(nt), -1.0);
    res.visitedBy.assign(static_cast<std::size_t>(nt), -1);

    const double cruise = m.aircraft.cruiseSpeed;

    // One full flight stack per aircraft.
    std::vector<Agent> agents;
    agents.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const TeamVehicle& v = team.vehicles[static_cast<std::size_t>(i)];
        MissionSpec mi = m;
        mi.team = {};
        mi.startPos = v.start;
        mi.startHeadingDeg = v.headingDeg;
        mi.startSpeed = v.speed;
        mi.sim.sensors.seed = m.sim.sensors.seed + 7919u * static_cast<std::uint32_t>(i);
        mi.sim.faults.clear();
        for (const Fault& f : m.sim.faults) {
            if (f.vehicle == i + 1) mi.sim.faults.push_back(f);
        }
        agents.emplace_back(i, v.name, buildSimulation(mi));
        Agent& a = agents.back();
        a.home = v.start;
        a.homeSpeed = v.speed;
        a.done.assign(static_cast<std::size_t>(nt), 0);
        a.orphanSince.assign(static_cast<std::size_t>(nt), -1.0);
        a.peers.resize(static_cast<std::size_t>(n));
    }

    // Heights that keep aircraft apart. In a search each has its own, all the way
    // home: only the one making the supply drop leaves it.
    const double level = sep.verticalBuffer + 10.0;
    auto searchAlt = [&](const Agent& a) { return m.search.altitude + level * a.id; };
    auto homeward = [&](const Agent& a) { return search && !a.claims ? Vec3{a.home.x, a.home.y, searchAlt(a)} : a.home; };
    auto route = [&](const Agent& a) {
        std::vector<Waypoint> wps;
        // Strips: in at the nearer end, out at the other. One already under
        // way is finished from here.
        Vec3 at = a.navValid ? a.nav.pos : a.home;
        const std::vector<Waypoint>& now = a.sim.navigator().waypoints();
        const std::size_t i = a.sim.navigator().currentIndex();
        const int underWay = search && i > 0 && i < now.size() && now[i].task >= 0 && now[i - 1].task == now[i].task ? now[i].task : -1;
        if (underWay >= 0 && contains(a.plan, underWay)) {
            wps.push_back(now[i]);
            at = now[i].pos;
        }
        for (int t : a.plan) {
            if (search) {
                if (t == underWay) continue;
                const Strip& s = strips[static_cast<std::size_t>(t)];
                const bool fromA = dist2(at, s.a) <= dist2(at, s.b);
                const std::string name = "strip " + std::to_string(t + 1);
                Vec3 in = fromA ? s.a : s.b, end = fromA ? s.b : s.a;
                in.z = end.z = searchAlt(a);
                wps.emplace_back(in, cruise, "start of " + name, t);
                wps.emplace_back(end, cruise, "end of " + name, t);
                at = wps.back().pos;
                continue;
            }
            const Waypoint& w = m.waypoints[static_cast<std::size_t>(t)];
            wps.emplace_back(w.pos, w.airspeed, targetName(t), t);
        }
        wps.emplace_back(homeward(a), a.homeSpeed, "launch point", -1);
        return wps;
    };
    auto arrival = [&](const Vec3& from, const std::vector<int>& plan, int task) {
        double d = 0.0;
        Vec3 at = from;
        for (int t : plan) {
            d += dist2(at, tp[static_cast<std::size_t>(t)]);
            at = tp[static_cast<std::size_t>(t)];
            if (t == task) break;
        }
        return d;
    };
    auto setDue = [&](Peer& p, double t) {
        const double planLen = p.plan.empty() ? 0.0 : arrival(p.pos, p.plan, p.plan.back());
        p.planDue = t + kOverdueFactor * planLen / cruise + kOverdueGraceS;
    };
    // Does teammate p still hold this target? Yes if it's working and has it in
    // its plan, and either we've heard from it lately, or it may just be out of
    // range and isn't overdue yet.
    auto holds = [&](const Peer& p, int task, double t, const Vec3& me) {
        if (!p.available || !contains(p.plan, task)) return false;
        const double age = t - p.heard;
        if (age <= cc.lostAfter) return true;
        const bool surelyInRange = dist2(me, p.pos) + cruise * age < cc.range;
        return !surelyInRange && t <= p.planDue;
    };
    auto predicted = [](const Peer& p, double t) {
        const double age = t - p.heard;
        return Vec3{p.pos.x + p.velE * age, p.pos.y + p.velN * age, p.pos.z + p.velU * age};
    };

    // Launch briefing: everyone starts with the same picture and runs the same auction.
    {
        std::vector<Bidder> bidders;
        for (const Agent& a : agents) bidders.push_back({a.home, a.home, {}, a.id});
        if (search) {
            // For each sweep, neighbouring blocks of strips, in the order the aircraft launch across them.
            for (int sweep = 0, first = 0; first < nt; ++sweep) {
                int end = first;
                while (end < nt && strips[static_cast<std::size_t>(end)].sweep == sweep) ++end;
                std::vector<std::size_t> order(bidders.size());
                for (std::size_t k = 0; k < order.size(); ++k) order[k] = k;
                const Vec3 across = tp[static_cast<std::size_t>(end - 1)] - tp[static_cast<std::size_t>(first)];
                auto along = [&](std::size_t k) { return bidders[k].home.x * across.x + bidders[k].home.y * across.y; };
                std::stable_sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return along(x) < along(y); });
                for (int k = 0; k < n; ++k) {
                    Bidder& b = bidders[order[static_cast<std::size_t>(k)]];
                    for (int t = k * (end - first) / n; t < (k + 1) * (end - first) / n; ++t) b.plan.push_back(first + t);
                }
                first = end;
            }
            for (Bidder& b : bidders) b.plan = orderStrips(b.plan, b.home);
        } else {
            planTeam(bidders, tp, pins);
        }
        for (Agent& a : agents) a.plan = bidders[static_cast<std::size_t>(a.id)].plan;
        for (Agent& a : agents) {
            for (const Agent& b : agents) {
                Peer& p = a.peers[static_cast<std::size_t>(b.id)];
                const double h = deg2rad(team.vehicles[static_cast<std::size_t>(b.id)].headingDeg);
                p.pos = b.home;
                p.velE = b.homeSpeed * std::sin(h);
                p.velN = b.homeSpeed * std::cos(h);
                p.plan = b.plan;
                setDue(p, 0.0);
            }
        }
    }

    // Search missions: break off to circle a possible sighting, make the
    // supply drop, or stand down. False: carry on searching strips.
    auto startRun = [&](Agent& a, const NavState& nav, Navigator& navigator) {
        // Into the wind, so the package only drifts back along the run.
        const double wind = std::sqrt(a.wind.x * a.wind.x + a.wind.y * a.wind.y);
        const double chi = wind >= 1.0 ? std::atan2(-a.wind.x, -a.wind.y)
                                       : std::atan2(a.site.x - nav.pos.x, a.site.y - nav.pos.y);
        const Vec3 u{std::sin(chi), std::cos(chi), 0.0};
        const Vec3 over{a.site.x, a.site.y, m.search.dropAltitude};
        a.runFrom = over - u * kDropRunIn;
        a.runTo = over + u * kDropRunOut;
        a.job = Agent::Job::Drop;
        navigator.clearOrbit();
        navigator.setRoute({{a.runFrom, cruise, "start of the supply run"}, {a.runTo, cruise, "end of the supply run"},
                            {homeward(a), a.homeSpeed, "launch point"}}, nav.pos);
        a.lastIndex = 0;
        a.sim.lookAhead();
    };
    auto standDown = [&](Agent& a, const NavState& nav, Navigator& navigator) {
        a.claims = false;
        a.stoodDown = true;
        a.plan.clear();
        navigator.clearOrbit();
        navigator.setRoute(route(a), nav.pos);
        a.lastIndex = 0;
        a.sim.lookAhead();
    };
    auto searchStep = [&](Agent& a, double t, const NavState& nav, Navigator& navigator, std::vector<SimEvent>& events) {
        const double k = t > 0.0 ? m.sim.physicsDt * m.sim.controlDivider / kWindAverageTau : 1.0;
        a.wind = a.wind + (Vec3{nav.windE, nav.windN, 0.0} - a.wind) * k;
        if (!a.found) {
            const std::vector<TargetTrack>& tracks = a.sim.cameraTracks();
            auto ruledOut = [&](const TargetTrack& tr) {
                for (const Vec3& p : a.ruledOut) {
                    if (dist2(p, {tr.e(), tr.n(), 0.0}) < kSamePlace) return true;
                }
                return false;
            };
            // Something to check: what it is circling, or anything seen often enough.
            // Once its first sweep is done, it goes back for even a single glimpse.
            const bool circling = a.job == Agent::Job::Confirm;
            const bool firstSweep = std::any_of(a.plan.begin(), a.plan.end(), [&](int s) { return strips[static_cast<std::size_t>(s)].sweep == 0; });
            const int need = firstSweep ? kSpotSightings : 1;
            int spotted = -1;
            if (circling && !ruledOut(tracks[static_cast<std::size_t>(a.spotted)])) spotted = a.spotted;
            for (std::size_t i = 0; i < tracks.size() && spotted < 0; ++i) {
                if (tracks[i].sightings >= need && !ruledOut(tracks[i])) spotted = static_cast<int>(i);
            }
            auto backToSearch = [&]() {
                a.job = Agent::Job::Sweep;
                navigator.clearOrbit();
                a.sim.lookAhead();
                return false;
            };
            if (spotted < 0) return circling ? backToSearch() : false;
            const TargetTrack& tr = tracks[static_cast<std::size_t>(spotted)];
            const Vec3 spot{tr.e(), tr.n(), searchAlt(a)};
            const double bearing = std::atan2(nav.pos.x - spot.x, nav.pos.y - spot.y);
            if (!circling || spotted != a.spotted) {
                a.job = Agent::Job::Confirm;
                a.spotted = spotted;
                a.circled = 0.0;
                events.push_back({t, "search", "Possible " + subject + " spotted: circling to check"});
            } else if (dist2(nav.pos, spot) < 1.5 * m.guidance.loiterRadius) {
                a.circled += wrapPi(bearing - a.lastBearing);
            }
            a.lastBearing = bearing;
            a.sim.lookAt(spotted, spot);
            navigator.setOrbit(spot, cruise);
            const double circles = a.circled / (2.0 * kPi);
            if (tr.evidence <= -kSureEvidence || (circles >= kMaxCircles && tr.evidence < 0.0)) {
                a.ruledOut.push_back({spot.x, spot.y, 0.0});
                res.search.ruledOut.push_back({t, a.id, spot});
                events.push_back({t, "search", "Not a " + subject + ": ruled out"});
                return backToSearch();
            }
            if (circles < kMinCircles || (tr.evidence < kSureEvidence && circles < kMaxCircles)) return true;
            a.found = a.claims = true;
            a.site = spot;
            events.push_back({t, "search", (subject == "campsite" ? "Campsite" : "Hiker") + std::string(" confirmed: starting the supply run")});
            if (res.search.foundAt < 0.0) {
                res.search.foundAt = t;
                res.search.foundBy = a.id;
                res.search.site = spot;
                res.search.mistaken = spotted != 0;
            }
            startRun(a, nav, navigator);
            return true;
        }
        if (a.delivered) {
            if (!a.stoodDown) standDown(a, nav, navigator);
            return true;
        }
        // Who makes the drop: whoever claims it (the lowest number if two do),
        // or if nobody does any more, the nearest aircraft still working.
        bool other = false, nearest = true;
        const double mine = dist2(nav.pos, a.site);
        for (int j = 0; j < n; ++j) {
            const Peer& p = a.peers[static_cast<std::size_t>(j)];
            if (j == a.id || !p.active) continue;
            if (p.claims && (!a.claims || j < a.id)) other = true;
            const double theirs = dist2(predicted(p, t), a.site);
            if (theirs < mine || (theirs == mine && j < a.id)) nearest = false;
        }
        if (!a.claims && !other && nearest) {
            a.claims = true;
            a.stoodDown = false;
            events.push_back({t, "search", "Taking over the supply drop"});
            startRun(a, nav, navigator);
        } else if (other && !a.stoodDown) {
            events.push_back({t, "search", "A teammate has found the " + subject + ": search over"});
            standDown(a, nav, navigator);
        }
        if (!a.claims || navigator.mode() != FlightMode::Mission || navigator.currentIndex() == 0) return true;

        // On the run: let go when the predicted landing draws level with them.
        if (navigator.currentIndex() == 1) {
            a.sim.lookAt(0, a.site);
            const Vec3 vel{nav.velE, nav.velN, nav.airspeed * std::sin(nav.gamma)};
            const double ue = (a.runTo.x - a.runFrom.x) / (kDropRunIn + kDropRunOut);
            const double un = (a.runTo.y - a.runFrom.y) / (kDropRunIn + kDropRunOut);
            // Into the wind it always falls less than this far ahead: no need to work it out sooner.
            if ((nav.pos.x - a.site.x) * ue + (nav.pos.y - a.site.y) * un < -200.0) return true;
            const Vec3 off = predictLanding(nav.pos, vel, a.wind, m.sim.camera.groundAlt) - a.site;
            if (off.x * ue + off.y * un < 0.0) return true;
            if (std::abs(off.x * un - off.y * ue) <= kMaxDropMiss) {
                a.delivered = true;
                SupplyDrop d;
                d.by = a.id;
                d.releasedAt = t;
                res.search.drops.push_back(d);
                events.push_back({t, "search", "Supplies released"});
                return true;
            }
        }
        events.push_back({t, "search", "Not lined up: going around"});
        startRun(a, nav, navigator);
        return true;
    };

    for (Agent& ag : agents) {
        Agent* a = &ag;
        ControlHooks hooks;

        // Before the navigator: update the picture of the team and re-plan.
        hooks.before = [&, a](double t, const NavState& nav, Navigator& navigator, std::vector<SimEvent>& events) {
            a->nav = nav;
            a->navValid = true;
            if (!a->briefed) {
                a->briefed = true;
                events.push_back({t, "team", a->plan.empty() ? search ? "Launch plan: no strips, standing by" : "Launch plan: no targets, standing by"
                                                             : "Launch plan: " + std::string(search ? "search " : "") + list(a->plan)});
            }
            bool allDone = true;
            for (char d : a->done) allDone = allDone && d;
            if (a->found) allDone = a->delivered;
            // A holding stack: each aircraft circles at its own altitude.
            navigator.setStandBy(!allDone, search ? homeward(*a).z : a->home.z + level * a->id);
            if (!a->available()) return;

            // Teammates: in contact, and still working on targets?
            for (int j = 0; j < n; ++j) {
                if (j == a->id) continue;
                Peer& p = a->peers[static_cast<std::size_t>(j)];
                const std::string& who = agents[static_cast<std::size_t>(j)].name;
                const bool silent = t - p.heard > cc.lostAfter;
                if (silent != p.silentLogged && (p.available || !silent)) {
                    const bool inRange = dist2(nav.pos, p.pos) + cruise * (t - p.heard) < cc.range;
                    events.push_back({t, "team", !silent ? "Back in contact with " + who
                                                 : inRange ? "Lost contact with " + who + " within radio range: its radio may have failed"
                                                           : "Lost contact with " + who + ": assuming it carries on with its plan"});
                    p.silentLogged = silent;
                }
                if (!silent && !p.available && !p.stoppedLogged && p.airborne) {
                    events.push_back({t, "team", who + (search ? " has dropped out of the search" : " has stopped working on targets")});
                }
                if (!silent) p.stoppedLogged = !p.available;
                p.active = p.available && !silent;
            }

            if (search && searchStep(*a, t, nav, navigator, events)) return;

            bool changed = false;
            // Drop targets known to be done.
            for (std::size_t i = 0; i < a->plan.size();) {
                if (a->done[static_cast<std::size_t>(a->plan[i])]) {
                    a->plan.erase(a->plan.begin() + static_cast<long>(i));
                    changed = true;
                } else {
                    ++i;
                }
            }
            // Two aircraft planning the same target: whoever gets there first keeps it.
            std::vector<int> yielded;
            for (std::size_t i = 0; i < a->plan.size();) {
                const int task = a->plan[i];
                const double mine = arrival(nav.pos, a->plan, task);
                bool drop = false;
                for (int j = 0; j < n && !drop; ++j) {
                    const Peer& p = a->peers[static_cast<std::size_t>(j)];
                    if (j == a->id || !holds(p, task, t, nav.pos)) continue;
                    const double theirs = arrival(predicted(p, t), p.plan, task);
                    if (theirs < mine || (theirs == mine && j < a->id)) drop = true;
                }
                if (drop) {
                    yielded.push_back(task);
                    a->plan.erase(a->plan.begin() + static_cast<long>(i));
                    changed = true;
                } else {
                    ++i;
                }
            }
            if (!yielded.empty()) events.push_back({t, "team", "Leaving " + list(yielded) + " to a teammate who is closer"});

            // Targets nobody is covering get re-auctioned after a short grace period.
            std::vector<int> orphans, stuck;
            for (int task = 0; task < nt; ++task) {
                const std::size_t ti = static_cast<std::size_t>(task);
                bool covered = a->done[ti] || contains(a->plan, task);
                for (int j = 0; j < n && !covered; ++j) {
                    const Peer& p = a->peers[static_cast<std::size_t>(j)];
                    covered = j != a->id && holds(p, task, t, nav.pos);
                }
                if (covered) {
                    a->orphanSince[ti] = -1.0;
                    continue;
                }
                if (a->orphanSince[ti] < 0.0) a->orphanSince[ti] = t;
                const double waited = t - a->orphanSince[ti];
                if (waited >= 3.0 * team.reallocateAfter) stuck.push_back(task);
                else if (waited >= team.reallocateAfter) orphans.push_back(task);
            }
            std::vector<int> taken;
            if (!stuck.empty()) {
                // Long-unclaimed: someone's auction result never got acted on. Take them.
                std::vector<Bidder> me{{nav.pos, a->home, a->plan, a->id}};
                auctionTasks(me, stuck, tp, pins);
                a->plan = me[0].plan;
                taken = stuck;
            }
            if (!orphans.empty()) {
                std::vector<Bidder> bidders;
                std::size_t self = 0;
                for (int j = 0; j < n; ++j) {
                    const Peer& p = a->peers[static_cast<std::size_t>(j)];
                    if (j == a->id) {
                        self = bidders.size();
                        bidders.push_back({nav.pos, a->home, a->plan, a->id});
                    } else if (p.active) {
                        bidders.push_back({predicted(p, t), agents[static_cast<std::size_t>(j)].home, p.plan, j});
                    }
                }
                auctionTasks(bidders, orphans, tp, pins);
                for (int task : orphans) {
                    if (contains(bidders[self].plan, task)) taken.push_back(task);
                }
                if (!taken.empty()) a->plan = bidders[self].plan;
            }
            if (!taken.empty()) {
                std::sort(taken.begin(), taken.end());
                res.reallocations += static_cast<int>(taken.size());
                // Targets of a teammate we've lost touch with may already be done: say so.
                std::vector<int> check, takeOver;
                for (int task : taken) {
                    bool silentOwner = false;
                    for (int j = 0; j < n && !silentOwner; ++j) {
                        const Peer& p = a->peers[static_cast<std::size_t>(j)];
                        silentOwner = j != a->id && p.available && t - p.heard > cc.lostAfter && contains(p.plan, task);
                    }
                    (silentOwner ? check : takeOver).push_back(task);
                }
                if (!takeOver.empty()) events.push_back({t, "team", "Taking over " + list(takeOver)});
                if (!check.empty()) {
                    events.push_back({t, "team", "No word for too long from the teammate flying " + list(check) + ": going to check"});
                }
                changed = true;
            }

            if (changed) {
                // Re-order our own route (other aircraft re-order theirs).
                if (search) {
                    a->plan = orderStrips(a->plan, nav.pos);
                } else {
                    Bidder mine{nav.pos, a->home, a->plan};
                    improveRoute(mine, tp);
                    a->plan = mine.plan;
                }
                navigator.setRoute(route(*a), nav.pos);
                a->lastIndex = 0;
            }
        };

        // After the navigator: record visits, then give way to traffic.
        hooks.after = [&, a](double t, const NavState& nav, Navigator& navigator, AutopilotTargets& tg, Frame& frame,
                             std::vector<SimEvent>& events) {
            const std::vector<Waypoint>& wps = navigator.waypoints();
            const std::size_t idx = std::min(navigator.currentIndex(), wps.size());
            for (std::size_t i = a->lastIndex; i < idx; ++i) {
                const int task = wps[i].task;
                if (task < 0) continue;
                if (i + 1 < wps.size() && wps[i + 1].task == task) continue;  // the start of a strip
                const std::size_t ti = static_cast<std::size_t>(task);
                a->done[ti] = 1;
                a->plan.erase(std::remove(a->plan.begin(), a->plan.end(), task), a->plan.end());
                if (res.visitedAt[ti] < 0.0) {
                    res.visitedAt[ti] = t;
                    res.visitedBy[ti] = a->id;
                    ++res.visited;
                    if (res.visited == nt) res.allVisitedAt = t;
                } else {
                    ++res.duplicates;
                }
            }
            a->lastIndex = idx;

            frame.target = -1;
            if (navigator.mode() == FlightMode::Mission && idx < wps.size()) frame.target = wps[idx].task;

            unsigned heard = 0;
            for (int j = 0; j < n; ++j) {
                if (j != a->id && t - a->peers[static_cast<std::size_t>(j)].lastRx <= 1.0) heard |= 1u << j;
            }
            frame.heard = heard;

            // Going down for the supply run: stay level until teammates below are well clear.
            if (a->claims && sep.enabled && navigator.mode() != FlightMode::Glide) {
                for (int j = 0; j < n; ++j) {
                    const Peer& p = a->peers[static_cast<std::size_t>(j)];
                    if (j == a->id || !p.airborne || t - p.heard > cc.lostAfter) continue;
                    const Vec3 q = predicted(p, t);
                    const bool between = q.z < nav.pos.z && q.z > tg.altitude;
                    if (between && dist2(q, nav.pos) < 5.0 * sep.minDistance) tg.altitude = std::max(tg.altitude, q.z + level);
                }
            }

            if (sep.enabled && navigator.mode() != FlightMode::Glide) {
                double soonest = std::numeric_limits<double>::infinity();
                int who = -1;
                Vec3 whoPos;
                double whoVelE = 0.0, whoVelN = 0.0, whoVelU = 0.0, whoTc = 0.0;
                for (int j = 0; j < n; ++j) {
                    const Peer& p = a->peers[static_cast<std::size_t>(j)];
                    if (j == a->id || !p.airborne || t - p.heard > cc.lostAfter) continue;
                    // Vertically, we occupy everything between where we are and
                    // where we're going: that covers climbing through someone's
                    // level, and keeps our own avoidance climb from ending early.
                    const Vec3 q = predicted(p, t);
                    const double lo = std::min(nav.pos.z, tg.altitude), hi = std::max(nav.pos.z, tg.altitude);
                    const double vgap = q.z < lo ? lo - q.z : q.z > hi ? q.z - hi : 0.0;
                    if (vgap >= sep.verticalBuffer) continue;
                    const double rx = q.x - nav.pos.x, ry = q.y - nav.pos.y;
                    const double wx = p.velE - nav.velE, wy = p.velN - nav.velN;
                    const double w2 = wx * wx + wy * wy;
                    const double tc = clamp(w2 > 1e-6 ? -(rx * wx + ry * wy) / w2 : 0.0, 0.0, sep.lookahead);
                    const double dx = rx + wx * tc, dy = ry + wy * tc;
                    if (std::sqrt(dx * dx + dy * dy) >= sep.minDistance) continue;
                    // Who gives way: the higher number; both when head-on; always to a glider.
                    const double dot = nav.velE * p.velE + nav.velN * p.velN;
                    const double norms = std::sqrt((nav.velE * nav.velE + nav.velN * nav.velN) *
                                                   (p.velE * p.velE + p.velN * p.velN));
                    const bool headOn = norms > 0.0 && dot < -0.7 * norms;
                    const bool giveWay = a->id > j || headOn || tc < 5.0 || p.mode == static_cast<int>(FlightMode::Glide);
                    if (giveWay && tc < soonest) {
                        soonest = tc;
                        who = j;
                        whoPos = q;
                        whoVelE = p.velE;
                        whoVelN = p.velN;
                        whoVelU = p.velU;
                        whoTc = tc;
                    }
                }
                if (who >= 0) {
                    if (!a->avoiding) {
                        // Turn whichever way opens the miss distance more (right if it's a tie).
                        const double speed = std::sqrt(nav.velE * nav.velE + nav.velN * nav.velN);
                        auto miss = [&](double sign) {
                            const double chi = tg.heading + sign * deg2rad(sep.turnDeg);
                            const double rx = whoPos.x - nav.pos.x, ry = whoPos.y - nav.pos.y;
                            const double wx = whoVelE - speed * std::sin(chi), wy = whoVelN - speed * std::cos(chi);
                            const double w2 = wx * wx + wy * wy;
                            const double tc = clamp(w2 > 1e-6 ? -(rx * wx + ry * wy) / w2 : 0.0, 0.0, sep.lookahead);
                            const double dx = rx + wx * tc, dy = ry + wy * tc;
                            return std::sqrt(dx * dx + dy * dy);
                        };
                        a->avoidSign = miss(-1.0) > miss(1.0) ? -1.0 : 1.0;
                        // And open up vertically: away from the other aircraft, never below 60 m.
                        const double step = sep.verticalBuffer + 15.0;
                        // Vertically: if both are climbing (or both descending), the
                        // lower number carries on and the higher reverses. Otherwise
                        // go away from where the other will be at the closest point,
                        // and at the same level the lower number climbs.
                        const double myVelU = nav.airspeed * std::sin(nav.gamma);
                        const bool sameWay = (myVelU > 1.0 && whoVelU > 1.0) || (myVelU < -1.0 && whoVelU < -1.0);
                        const double dz = nav.pos.z + myVelU * whoTc - (whoPos.z + whoVelU * whoTc);
                        bool up = sameWay ? (a->id < who) == (myVelU > 0.0) : std::abs(dz) < 5.0 ? a->id < who : dz > 0.0;
                        // Descend no lower than 60 m; with less than 15 m of room, climb instead.
                        const double room = std::min(step, tg.altitude - 60.0);
                        a->avoidClimb = up || room < 15.0 ? step : -room;
                        a->avoidAlt = std::max(60.0, std::min(tg.altitude, nav.pos.z) + a->avoidClimb);
                        if (a->avoidClimb > 0.0) a->avoidAlt = std::max(tg.altitude, nav.pos.z) + a->avoidClimb;
                        events.push_back({t, "traffic", "Traffic: " + agents[static_cast<std::size_t>(who)].name +
                                                            " too close, turning " + (a->avoidSign > 0 ? "right" : "left") +
                                                            (a->avoidClimb > 0 ? " and climbing" : " and descending")});
                    }
                    a->avoiding = true;
                    a->avoidUntil = t + 2.0;
                } else if (a->avoiding && t >= a->avoidUntil) {
                    a->avoiding = false;
                    events.push_back({t, "traffic", "Clear of traffic"});
                }
            } else if (a->avoiding) {
                a->avoiding = false;
            }
            if (a->avoiding) {
                tg.heading = wrapPi(tg.heading + a->avoidSign * deg2rad(sep.turnDeg));
                // Hold the give-way altitude even if the target altitude changes meanwhile.
                tg.altitude = a->avoidClimb > 0.0 ? std::max(tg.altitude, a->avoidAlt) : std::min(tg.altitude, a->avoidAlt);
            }
            frame.avoiding = a->avoiding;
        };

        ag.sim.setHooks(hooks);
        if (observers_[static_cast<std::size_t>(ag.id)]) ag.sim.setObserver(observers_[static_cast<std::size_t>(ag.id)]);
    }

    // Camera: every aircraft looks for the same targets, which really are
    // where they are (one draw for the whole team).
    std::vector<Vec3> cues;
    for (const Waypoint& w : m.waypoints) cues.push_back(w.pos);
    std::vector<Vec3> truth = cameraTruth(cues, m.sim.camera, m.sim.sensors.seed);
    if (search) {
        res.search.scene = searchScene(m);
        cues = truth = res.search.scene.objects;
    }
    for (Agent& a : agents) {
        if (search) a.sim.setSearchTargets(truth, [&](const CameraConfig& c, std::size_t i, const Vec3& from) { return res.search.scene.spotChance(c, i, from); });
        else a.sim.setCameraTargets(cues, truth);
        a.sim.begin();
        a.sim.navigator().setRoute(route(a), a.home);
    }

    const double physicsDt = m.sim.physicsDt;
    const int div = m.sim.controlDivider;
    const double controlHz = 1.0 / (physicsDt * div);
    const long msgDiv = std::max(1L, std::lround(controlHz / cc.rateHz));
    Rng radio(m.sim.sensors.seed ^ 0xC0A11E5u);
    std::vector<char> inside(static_cast<std::size_t>(n * n), 0);
    std::vector<Package> packages;  // one per drop

    for (long step = 0;; ++step) {
        const double t = static_cast<double>(step) * physicsDt;
        const bool control = step % div == 0;
        const long k = step / div;

        // Radio: broadcasts from everyone's latest state, before anyone steps.
        if (control && k > 0 && k % msgDiv == 0) {
            std::vector<Message> msgs(static_cast<std::size_t>(n));
            for (const Agent& a : agents) {
                Message& msg = msgs[static_cast<std::size_t>(a.id)];
                msg.pos = a.nav.pos;
                msg.velE = a.nav.velE;
                msg.velN = a.nav.velN;
                msg.velU = a.nav.airspeed * std::sin(a.nav.gamma);
                msg.mode = static_cast<int>(a.sim.navigator().mode());
                msg.available = a.available();
                msg.airborne = !a.sim.finished();
                msg.plan = a.plan;
                msg.done = a.done;
                msg.found = a.found;
                msg.delivered = a.delivered;
                msg.claims = a.claims;
                msg.site = a.site;
                msg.ruledOut = a.ruledOut;
            }
            for (int from = 0; from < n; ++from) {
                const Agent& src = agents[static_cast<std::size_t>(from)];
                for (int to = 0; to < n; ++to) {
                    if (to == from) continue;
                    const double u = radio.uniform();
                    if (!src.sim.linkOk()) continue;
                    ++res.messagesSent;
                    Agent& dst = agents[static_cast<std::size_t>(to)];
                    const Vec3& ps = src.sim.lastFrame().state.pos;
                    const Vec3& pd = dst.sim.lastFrame().state.pos;
                    const double dz = ps.z - pd.z;
                    const double d = std::sqrt((ps.x - pd.x) * (ps.x - pd.x) + (ps.y - pd.y) * (ps.y - pd.y) + dz * dz);
                    if (!dst.sim.linkOk() || d > cc.range || u < cc.dropRate) continue;
                    ++res.messagesDelivered;
                    const Message& msg = msgs[static_cast<std::size_t>(from)];
                    Peer& p = dst.peers[static_cast<std::size_t>(from)];
                    p.heard = t;
                    p.lastRx = t;
                    p.pos = msg.pos;
                    p.velE = msg.velE;
                    p.velN = msg.velN;
                    p.velU = msg.velU;
                    p.mode = msg.mode;
                    p.available = msg.available;
                    p.airborne = msg.airborne;
                    p.plan = msg.plan;
                    p.claims = msg.claims;
                    if (msg.found && !dst.found) {
                        dst.found = true;
                        dst.site = msg.site;
                    }
                    if (msg.delivered) dst.delivered = true;
                    for (const Vec3& spot : msg.ruledOut) {
                        bool known = false;
                        for (const Vec3& q : dst.ruledOut) known = known || dist2(spot, q) < kSamePlace;
                        if (!known) dst.ruledOut.push_back(spot);
                    }
                    setDue(p, t);
                    for (std::size_t ti = 0; ti < msg.done.size(); ++ti) {
                        if (msg.done[ti]) dst.done[ti] = 1;
                    }
                }
            }
        }

        bool any = false;
        for (Agent& a : agents) {
            if (a.sim.finished()) continue;
            if (a.sim.step()) any = true;
        }

        // Supply packages, in the real wind (with the gusts at the aircraft that dropped them).
        for (std::size_t i = 0; i < res.search.drops.size(); ++i) {
            SupplyDrop& d = res.search.drops[i];
            const Frame& f = agents[static_cast<std::size_t>(d.by)].sim.lastFrame();
            if (i == packages.size()) {
                const AircraftState& s = f.state;
                const double horiz = s.airspeed * std::cos(s.gamma);
                packages.push_back({s.pos, Vec3{horiz * std::sin(s.heading), horiz * std::cos(s.heading), s.airspeed * std::sin(s.gamma)} + f.wind});
                d.path.push_back({t, s.pos});
            }
            if (d.landedAt >= 0.0) continue;
            any = true;
            Package& p = packages[i];
            p.step(f.wind, physicsDt);
            if (p.pos.z <= m.sim.camera.groundAlt) {
                d.landedAt = t + physicsDt;
                d.landed = p.pos;
                d.miss = dist2(p.pos, truth[0]);
            }
            if (d.landedAt >= 0.0 || t + physicsDt >= d.path.back().first + 0.2) d.path.push_back({t + physicsDt, p.pos});
        }

        // Separation, measured on the truth.
        if (control) {
            for (int i = 0; i < n; ++i) {
                const Agent& a = agents[static_cast<std::size_t>(i)];
                for (int j = i + 1; j < n; ++j) {
                    const Agent& b = agents[static_cast<std::size_t>(j)];
                    const std::size_t key = static_cast<std::size_t>(i * n + j);
                    if (a.sim.finished() || b.sim.finished() || !a.navValid || !b.navValid) {
                        inside[key] = 0;
                        continue;
                    }
                    const Vec3& pa = a.sim.lastFrame().state.pos;
                    const Vec3& pb = b.sim.lastFrame().state.pos;
                    const double dh = std::sqrt((pa.x - pb.x) * (pa.x - pb.x) + (pa.y - pb.y) * (pa.y - pb.y));
                    const double dz = std::abs(pa.z - pb.z);
                    res.minSeparation = std::min(res.minSeparation, std::sqrt(dh * dh + dz * dz));
                    const bool in = dh < sep.minDistance && dz < sep.verticalBuffer;
                    if (in && !inside[key]) ++res.separationLosses;
                    inside[key] = in;
                }
            }
        }
        if (!any) {
            res.time = t + physicsDt;
            break;
        }
    }

    for (Agent& a : agents) {
        res.names.push_back(a.name);
        res.vehicles.push_back(a.sim.finish());
        res.time = std::max(res.time, res.vehicles.back().time);
    }
    // Pool every aircraft's sightings of each target.
    if (m.sim.camera.enabled) {
        std::vector<TargetTrack> pooled(cues.size());
        for (const Agent& a : agents) {
            for (std::size_t t = 0; t < pooled.size(); ++t) pooled[t].merge(a.sim.cameraTracks()[t]);
        }
        res.located = summarizeTracks(cues, truth, pooled);
    }
    return res;
}

}  // namespace lettuce
