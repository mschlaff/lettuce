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
//            many pixels tall they are. Trees hide them from some
//            directions and not others, so if the first sweep finds nobody,
//            a second goes over the area crossways.
//   Confirm  After kSpotSightings the aircraft circles the spot and zooms in. Seeing it
//            from every side averages out the compass error, and each look is
//            noisy evidence for or against: it keeps circling until it is
//            99% sure, for kMinCircles to kMaxCircles. A lookalike is ruled out, by
//            radio for the whole team, and the search goes on. Once its
//            first sweep is done it goes back to check anything it only glimpsed.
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
constexpr double kSearchZoom = 3.0;     // how far the camera zooms in on a spot it is checking
constexpr double kZoomTau = 0.5;        // s
constexpr double kLookSigma = 3.0;      // noise on one look's evidence, where a hiker averages +1 and a lookalike -1
constexpr double kSureEvidence = 20.7;  // total that makes it 99% sure: ln(99) * sigma^2 / 2
constexpr double kMinCircles = 0.5;     // seen from two sides at least, so the spot is located well enough
constexpr double kMaxCircles = 1.5;     // then go with the likelier answer
constexpr double kSamePlace = 40.0;     // m: closer than this to a ruled-out spot is the same thing
constexpr double kMaxDropMiss = 20.0;   // m to the side; further off, go around
constexpr double kDropRunIn = 1200.0;   // m, run up to the hiker: shorter, and it often has to go around
constexpr double kWindAverageTau = 30.0; // s: gusts come and go during the fall, so aim with the average wind
constexpr double kDropRunOut = 900.0;   // m, and past them

// One strip to fly, from a to b or b to a. `mid` stands for it in distance sums.
struct Strip {
    Vec3 a, b, mid;
    int sweep = 0;  // 1: the second sweep, crossways
};
// How wide a strip of ground the camera covers, and how far ahead of the
// aircraft the near edge of its view is, when looking ahead from `altitude`.
double searchSwath(const CameraConfig& c, double altitude);
double searchLookAhead(const CameraConfig& c, double altitude);
std::vector<Strip> searchStrips(const MissionSpec& m);
bool insideArea(const std::vector<Waypoint>& corners, double e, double n);
struct Wood {
    double e, n, r;  // a round patch of trees
};
// What is really out there, all from the seed.
struct SearchScene {
    std::vector<Vec3> objects;  // the hiker or campsite, then the lookalikes
    std::vector<Wood> woods;
    // Per object, how open the trees are toward each compass direction
    // (0-1, lower is more open); empty in the open.
    std::vector<std::vector<double>> canopy;
    double size = 1.7;          // m, what the camera has to pick out
    // Chance of spotting object i in one frame from here. Under trees it is
    // hidden or not for a whole sector of directions, so flying past again
    // the same way doesn't help. Looking down more steeply does.
    // shortcut: frames are otherwise independent, and the ground is flat;
    // hills need a terrain map.
    double spotChance(const CameraConfig& c, std::size_t i, const Vec3& from) const;
};
SearchScene searchScene(const MissionSpec& m);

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

struct RuledOut {
    double time;
    int by;
    Vec3 pos;
};

struct SearchResult {
    std::vector<Strip> strips;
    SearchScene scene;
    std::vector<RuledOut> ruledOut;
    bool mistaken = false;      // the spot it confirmed was a lookalike
    double foundAt = -1.0;      // s, when the spot was confirmed
    int foundBy = -1;
    Vec3 site;                  // where the aircraft worked out they are
    std::vector<SupplyDrop> drops;
    bool delivered() const { return !drops.empty() && drops.front().landedAt >= 0.0 && !mistaken; }
};

}  // namespace lettuce
