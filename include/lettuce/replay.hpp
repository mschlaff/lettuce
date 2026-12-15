#pragma once
// Records a simulation as a compact JSON replay for the browser viewer
// (web/viewer.html). Frames (truth, estimate, uncertainty, mode, fault
// flags) are downsampled to `rateHz`; events come from the simulation at
// full rate, so their times are exact.

#include <ostream>
#include <string>
#include <vector>

#include "lettuce/mission.hpp"
#include "lettuce/sim.hpp"
#include "lettuce/team.hpp"

namespace lettuce {

class ReplayRecorder {
public:
    explicit ReplayRecorder(double rateHz = 10.0) : period_(1.0 / rateHz) {}

    // Pass to Simulation::setObserver via a lambda.
    void onFrame(const Frame& f);

    // Writes the replay, embedding the full mission so the viewer can
    // reopen it in the planner.
    void write(std::ostream& out, const MissionSpec& mission, const SimResult& result) const;

    std::size_t frameCount() const { return frames_.size(); }
    const std::vector<Frame>& frames() const { return frames_; }

private:
    double period_;
    double nextSampleTime_ = 0.0;
    std::vector<Frame> frames_;
};

// A team replay: the shared targets and result, then one recording per aircraft.
void writeTeamReplay(std::ostream& out, const MissionSpec& mission, const TeamResult& result,
                     const std::vector<ReplayRecorder>& recorders);

}  // namespace lettuce
