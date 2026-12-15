#pragma once
// Records a simulation as a compact JSON replay for the browser viewer
// (web/viewer.html). Frames are downsampled to `rateHz`; waypoint
// arrivals and mission start/end are recorded as events at full rate.

#include <ostream>
#include <string>
#include <vector>

#include "lettuce/mission.hpp"
#include "lettuce/sim.hpp"

namespace lettuce {

struct ReplayEvent {
    double time = 0.0;
    std::string kind;   // "start", "waypoint", "complete"
    std::string text;
};

class ReplayRecorder {
public:
    explicit ReplayRecorder(double rateHz = 10.0) : period_(1.0 / rateHz) {}

    // Pass to Simulation::setObserver via a lambda.
    void onFrame(const Frame& f);

    // Writes the replay, embedding the full mission so the viewer can
    // reopen it in the planner.
    void write(std::ostream& out, const MissionSpec& mission, const SimResult& result) const;

    std::size_t frameCount() const { return frames_.size(); }
    const std::vector<ReplayEvent>& events() const { return events_; }

private:
    double period_;
    double nextSampleTime_ = 0.0;
    bool started_ = false;
    std::size_t lastWp_ = 0;
    std::vector<Frame> frames_;
    std::vector<ReplayEvent> events_;
};

}  // namespace lettuce
