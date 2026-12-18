#pragma once
// Search and supply drop: find a lost hiker or campsite somewhere in an
// area, then parachute supplies to them.
//
// In a search mission the waypoints are the corners of the area. The flight
// software only knows the corners: where the hiker is comes from the seed,
// and the aircraft have to see them.
//
//   Sweep    The area is cut into parallel strips a little narrower than the
//            camera's view, shared out in neighbouring blocks, one per
//            aircraft. The camera looks ahead and down. Each frame with the
//            hiker in view has a chance of spotting them that grows with how
//            many pixels tall they are.
//   Confirm  After kSpotSightings the aircraft circles the spot once. Seeing
//            it from every side averages out the compass error. Once its
//            strips are done it goes back to check anything it only glimpsed.
//   Drop     It flies a run into the estimated average wind, predicting every step
//            where the package would land if let go now, and releases when
//            that is level with the hiker. Too far to the side: it goes
//            around. The others stop searching and circle over their launch
//            points until the drop is done; if the dropping aircraft fails,
//            the nearest of them takes over (every aircraft carries supplies).
//
// Everything is deterministic and mirrored in web/engine.js.

#include <cstdint>
#include <string>
#include <vector>

#include "lettuce/math.hpp"
#include "lettuce/mission.hpp"

namespace lettuce {

constexpr int kSpotSightings = 3;       // sightings before breaking off to circle
constexpr double kMaxDropMiss = 20.0;   // m to the side; further off, go around
constexpr double kDropRunIn = 1600.0;   // m, run up to the hiker: room to settle on the line after a U-turn
constexpr double kWindAverageTau = 30.0; // s: gusts come and go during the fall, so aim with the average wind
constexpr double kDropRunOut = 600.0;   // m, and past them

// One strip to fly, from a to b or b to a. `mid` stands for it in distance sums.
struct Strip {
    Vec3 a, b, mid;
};
// How wide a strip of ground the camera covers, and how far ahead of the
// aircraft the near edge of its view is, when looking ahead from `altitude`.
double searchSwath(const CameraConfig& c, double altitude);
double searchLookAhead(const CameraConfig& c, double altitude);
std::vector<Strip> searchStrips(const MissionSpec& m);
bool insideArea(const std::vector<Waypoint>& corners, double e, double n);
// Where the hiker or campsite really is: anywhere in the area, from the seed.
Vec3 searchTruth(const MissionSpec& m);
double subjectSize(const std::string& subject);  // m, what the camera has to pick out
// Chance of spotting something this many pixels tall in one frame.
// shortcut: frames are independent and the ground is bare; trees and terrain
// need a map of what is hidden from where.
double spotChance(double pixels);

// A supply package: one second of free fall, then a parachute.
struct Package {
    Vec3 pos, vel;
    double age = 0.0;  // s since release
    void step(const Vec3& wind, double dt);
};
// Where it would come down, released here and now.
Vec3 predictLanding(const Vec3& pos, const Vec3& vel, const Vec3& wind, double ground);

struct SupplyDrop {
    int by = 0;                 // aircraft index
    double releasedAt = 0.0, landedAt = -1.0;
    Vec3 landed;
    double miss = -1.0;         // m from the hiker, once landed
    std::vector<std::pair<double, Vec3>> path;  // for the replay, 5 Hz
};

struct SearchResult {
    std::vector<Strip> strips;
    double foundAt = -1.0;      // s, when the spot was confirmed
    int foundBy = -1;
    Vec3 site;                  // where the aircraft worked out they are
    std::vector<SupplyDrop> drops;
    bool delivered() const { return !drops.empty() && drops.front().landedAt >= 0.0; }
};

}  // namespace lettuce
