#pragma once
// Multi-vehicle coordination: several aircraft share a set of targets.
//
// Each aircraft runs the full single-vehicle stack (sensors, EKF,
// navigator, failsafes, autopilot) plus a small team layer:
//
//   Radio      Every aircraft broadcasts its estimated position and
//              velocity, its status, its current plan and the targets it
//              knows are done, a few times a second. Each message to each
//              teammate is dropped at random, beyond radio range, or when
//              either aircraft's radio has failed (a link-loss fault).
//
//   Allocation Targets are shared out by an auction at launch: one target
//              at a time goes to whichever aircraft can add it with the
//              shortest resulting route (including the trip home), which
//              keeps the workload even. Every aircraft runs the same
//              auction on what it knows, so no ground station is needed.
//              Afterwards, a target nobody is covering (its aircraft went
//              silent, turned for home, or a plan message was lost) is
//              re-auctioned among the aircraft still working, and if two
//              aircraft both plan to visit a target, the one that would get
//              there first keeps it.
//
//   Traffic    Each aircraft predicts where its teammates will be from
//              their last message and checks the closest point of
//              approach over the next `lookahead` seconds. If it would come
//              within `minDistance` at a similar altitude, it gives way by
//              offsetting its course by `turnDeg`, to whichever side opens
//              the miss distance more (right on a tie), and by climbing or
//              descending away from the other aircraft until the horizontal
//              conflict has passed. The higher-numbered
//              aircraft gives way; both do when head-on or less than 5 s
//              apart, and a gliding aircraft (engine out) never has to.
//
// Everything is deterministic and mirrored in web/engine.js.

#include <cstdint>
#include <string>
#include <vector>

#include "lettuce/mission.hpp"
#include "lettuce/sim.hpp"

namespace lettuce {

struct TeamResult {
    std::vector<std::string> names;
    std::vector<SimResult> vehicles;
    int targets = 0;
    int visited = 0;
    int duplicates = 0;              // visits to targets someone had already visited
    std::vector<double> visitedAt;   // per target, first visit time, or -1
    std::vector<int> visitedBy;      // per target, aircraft index, or -1
    double allVisitedAt = -1.0;      // s, or -1 if some were never visited
    double time = 0.0;               // s, when the last aircraft finished
    double minSeparation = 1e9;      // m, closest any two airborne aircraft came (3D, truth)
    int separationLosses = 0;        // times two aircraft came inside minDistance at a similar altitude
    long messagesSent = 0;
    long messagesDelivered = 0;
    int reallocations = 0;           // targets taken over from another aircraft's share

    bool allVisited() const { return visited == targets; }
    // Every target visited, and no aircraft crashed or ran out of time.
    bool success() const;
    std::string outcomeText() const;
};

// Greedy auction (exposed for tests). Inserts each task into the plan of
// the bidder whose route (start -> plan -> home) ends up shortest; ties go
// to the smaller increase, then the lower bidder, task and position.
struct Bidder {
    Vec3 start;
    Vec3 home;
    std::vector<int> plan;
};
void auctionTasks(std::vector<Bidder>& bidders, const std::vector<int>& tasks,
                  const std::vector<Vec3>& targetPos);
double planLength(const Bidder& b, const std::vector<Vec3>& targetPos);

class TeamSimulation {
public:
    explicit TeamSimulation(const MissionSpec& m);

    // Optional per-aircraft observer (e.g. a ReplayRecorder).
    void setObserver(std::size_t vehicle, FrameObserver obs);
    std::size_t size() const { return spec_.team.vehicles.size(); }

    TeamResult run();

private:
    MissionSpec spec_;
    std::vector<FrameObserver> observers_;
};

}  // namespace lettuce
