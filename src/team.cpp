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
};

}  // namespace

bool TeamResult::success() const {
    if (!allVisited()) return false;
    for (const SimResult& r : vehicles) {
        if (r.outcome == Outcome::Crashed || r.outcome == Outcome::TimeLimit) return false;
    }
    return true;
}

std::string TeamResult::outcomeText() const {
    if (allVisited()) {
        const long s = std::lround(allVisitedAt);
        return "All " + std::to_string(targets) + " targets visited by " + std::to_string(s / 60) + ":" +
               (s % 60 < 10 ? "0" : "") + std::to_string(s % 60);
    }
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

void auctionTasks(std::vector<Bidder>& bidders, const std::vector<int>& tasksIn,
                  const std::vector<Vec3>& tp) {
    std::vector<int> tasks = tasksIn;
    while (!tasks.empty() && !bidders.empty()) {
        double bestLen = std::numeric_limits<double>::infinity(), bestMarg = bestLen;
        std::size_t ba = 0, bt = 0, bp = 0;
        for (std::size_t a = 0; a < bidders.size(); ++a) {
            const Bidder& b = bidders[a];
            const double base = planLength(b, tp);
            for (std::size_t ti = 0; ti < tasks.size(); ++ti) {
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
        std::vector<int>& plan = bidders[ba].plan;
        plan.insert(plan.begin() + static_cast<long>(bp), tasks[bt]);
        tasks.erase(tasks.begin() + static_cast<long>(bt));
    }
}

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
    double avoidClimb = 0.0;  // m added to the target altitude while giving way
    SimResult result;

    Agent(int i, std::string n, Simulation s) : id(i), name(std::move(n)), sim(std::move(s)) {}

    bool briefed = false;

    bool available() const {
        if (sim.finished()) return false;
        const FlightMode m = sim.navigator().mode();
        return m == FlightMode::Mission || m == FlightMode::Hold;
    }
};

}  // namespace

TeamSimulation::TeamSimulation(const MissionSpec& m) : spec_(m), observers_(m.team.vehicles.size()) {}

void TeamSimulation::setObserver(std::size_t vehicle, FrameObserver obs) {
    if (vehicle < observers_.size()) observers_[vehicle] = std::move(obs);
}

TeamResult TeamSimulation::run() {
    const MissionSpec& m = spec_;
    const TeamSpec& team = m.team;
    const int n = static_cast<int>(team.vehicles.size());
    const int nt = static_cast<int>(m.waypoints.size());
    const CommsConfig& cc = team.comms;
    const SeparationConfig& sep = team.separation;

    std::vector<Vec3> tp;
    for (const Waypoint& w : m.waypoints) tp.push_back(w.pos);

    TeamResult res;
    res.targets = nt;
    res.visitedAt.assign(static_cast<std::size_t>(nt), -1.0);
    res.visitedBy.assign(static_cast<std::size_t>(nt), -1);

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

    auto route = [&](const Agent& a) {
        std::vector<Waypoint> wps;
        for (int t : a.plan) {
            const Waypoint& w = m.waypoints[static_cast<std::size_t>(t)];
            wps.emplace_back(w.pos, w.airspeed, targetName(t), t);
        }
        wps.emplace_back(a.home, a.homeSpeed, "launch point", -1);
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
    const double cruise = m.aircraft.cruiseSpeed;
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
        for (const Agent& a : agents) bidders.push_back({a.home, a.home, {}});
        std::vector<int> all;
        for (int t = 0; t < nt; ++t) all.push_back(t);
        auctionTasks(bidders, all, tp);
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

    for (Agent& ag : agents) {
        Agent* a = &ag;
        ControlHooks hooks;

        // Before the navigator: update the picture of the team and re-plan.
        hooks.before = [&, a](double t, const NavState& nav, Navigator& navigator, std::vector<SimEvent>& events) {
            a->nav = nav;
            a->navValid = true;
            if (!a->briefed) {
                a->briefed = true;
                events.push_back({t, "team", a->plan.empty() ? "Launch plan: no targets, standing by"
                                                             : "Launch plan: " + listTargets(a->plan)});
            }
            bool allDone = true;
            for (char d : a->done) allDone = allDone && d;
            // A holding stack: each aircraft circles at its own altitude.
            navigator.setStandBy(!allDone, a->home.z + (sep.verticalBuffer + 10.0) * a->id);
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
                    events.push_back({t, "team", who + " has stopped working on targets"});
                }
                if (!silent) p.stoppedLogged = !p.available;
                p.active = p.available && !silent;
            }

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
            if (!yielded.empty()) events.push_back({t, "team", "Leaving " + listTargets(yielded) + " to a teammate who is closer"});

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
                std::vector<Bidder> me{{nav.pos, a->home, a->plan}};
                auctionTasks(me, stuck, tp);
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
                        bidders.push_back({nav.pos, a->home, a->plan});
                    } else if (p.active) {
                        bidders.push_back({predicted(p, t), agents[static_cast<std::size_t>(j)].home, p.plan});
                    }
                }
                auctionTasks(bidders, orphans, tp);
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
                if (!takeOver.empty()) events.push_back({t, "team", "Taking over " + listTargets(takeOver)});
                if (!check.empty()) {
                    events.push_back({t, "team", "No word for too long from the teammate flying " + listTargets(check) + ": going to check"});
                }
                changed = true;
            }

            if (changed) {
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
                        // At the same level the lower number climbs and the higher descends.
                        // (compared where both will be at the closest point, so a
                        // teammate already climbing through our level is allowed for)
                        const double myVelU = nav.airspeed * std::sin(nav.gamma);
                        const double dz = nav.pos.z + myVelU * whoTc - (whoPos.z + whoVelU * whoTc);
                        const bool up = std::abs(dz) < 5.0 ? a->id < who : dz > 0.0;
                        a->avoidClimb = up || tg.altitude - step < 60.0 ? step : -step;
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
                tg.altitude += a->avoidClimb;
            }
            frame.avoiding = a->avoiding;
        };

        ag.sim.setHooks(hooks);
        if (observers_[static_cast<std::size_t>(ag.id)]) ag.sim.setObserver(observers_[static_cast<std::size_t>(ag.id)]);
    }

    for (Agent& a : agents) {
        a.sim.begin();
        a.sim.navigator().setRoute(route(a), a.home);
    }

    const double physicsDt = m.sim.physicsDt;
    const int div = m.sim.controlDivider;
    const double controlHz = 1.0 / (physicsDt * div);
    const long msgDiv = std::max(1L, std::lround(controlHz / cc.rateHz));
    Rng radio(m.sim.sensors.seed ^ 0xC0A11E5u);
    std::vector<char> inside(static_cast<std::size_t>(n * n), 0);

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
    return res;
}

}  // namespace lettuce
