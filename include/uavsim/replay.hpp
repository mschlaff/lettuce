#pragma once
// Records a simulation as a compact JSON replay for the browser viewer
// (web/viewer.html). Frames are downsampled to `rateHz`; waypoint
// arrivals and mission start/end are recorded as events at full rate.

#include <ostream>
#include <string>
#include <vector>

#include "uavsim/sim.hpp"

namespace uavsim {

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

    // Writes the replay. `name` labels the run in the viewer.
    void write(std::ostream& out, const std::string& name, const std::vector<Waypoint>& wps,
               const Vec3& wind, const SimConfig& cfg, const AircraftParams& params,
               const SimResult& result) const;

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

}  // namespace uavsim
