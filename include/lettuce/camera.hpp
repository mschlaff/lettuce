#pragma once
// Gimballed camera and target localization.
//
// Each aircraft carries a pan/tilt camera ball under the fuselage. It is
// pointed at the target the aircraft is flying to, and any target that falls
// inside the image is detected at a pixel (u, v). The flight software turns
// that pixel back into a point on the ground:
//
//   ray in the camera   r_c = ((u - cx) / f, (v - cy) / f, 1)     pinhole model
//   ray in the world    r_w = q_body * q_pan * q_tilt * q_opt * q_roll * r_c
//   ground point        p = pos + t r_w,  with t so that p.z = ground height
//
// q_body is the attitude quaternion (yaw from heading, pitch from flight path
// angle, roll from bank), q_pan and q_tilt are the gimbal angles, q_roll levels the picture, and q_opt
// turns the optical frame (x right, y down, z along the lens) into the
// gimbal frame (x forward along the lens, y left, z up).
//
// Which target to look at: always the one being flown to. With none (holding,
// returning home) it looks ahead and down. It never looks back at a target it
// has passed.
//
// The gimbal is stabilized so the picture is steady. It moves every control
// step, not just once per camera frame, at up to slewDegPerS per axis:
//   attitude  the bank, flight path and heading estimates are noisy from one
//             step to the next. The gimbal's own rate gyro (modeled as
//             perfect over one control step) carries its attitude forward,
//             and the estimates only correct it slowly (kGimbalAttitudeTau).
//   aim       the line to the target is carried forward with the estimated
//             velocity, and GPS fixes and new sightings ease it to its new
//             value (kGimbalAimTau) instead of making it jump.
//   swing     changing targets eases the line of sight over in one move, in
//             world azimuth and depression: it starts at the rate it was
//             already turning, peaks at about kSwingPeakDegPerS, and lands on
//             the new target without overshoot. That is about how fast the
//             aircraft turns, so the gimbal itself moves little in a corner.
//   roll      the picture is turned about the lens to keep the horizon level
//             when the aircraft banks. This is done electronically, so it has
//             no slew limit.
// This only steers the camera. Targets are still located with the raw
// estimates below.
//
// The simulator makes the pixel from the TRUE pose, and the flight software
// projects it back with what it BELIEVES: the EKF position and altitude, its
// heading (bias corrected), the noisy bank and flight path angle readings and
// the gimbal encoder readings. So every navigation error ends up as a ground
// error, and grows with range: an angle error e moves the point by about
// slant^2 / height * e. Each target's position is the weighted mean of its
// sightings, weighted by 1 / (that error)^2, so close, steep looks count most.
//
// Targets are reported ("cued") at the waypoint positions, but the real thing
// is somewhere near there (cueSigma). The camera finds where it actually is.
// Mirrored in web/engine.js.

#include <cstdint>
#include <vector>

#include "lettuce/math.hpp"

namespace lettuce {

struct CameraConfig {
    bool enabled = true;
    int widthPx = 1280;
    int heightPx = 720;
    double hfovDeg = 30.0;          // horizontal field of view (a zoomed EO camera)
    double rateHz = 5.0;            // frames processed per second
    double slewDegPerS = 240.0;     // how fast the gimbal can turn, per axis
    double pixelSigma = 1.5;        // px, detector centroid noise
    double gimbalSigmaDeg = 0.1;    // gimbal encoder noise, per axis
    double minDepressionDeg = 15.0; // ignore sightings flatter than this (ground error explodes)
    double maxRange = 3000.0;       // m, slant range limit for detection
    double cueSigma = 20.0;         // m, per axis: how far a target really is from where it was reported
    double groundAlt = 0.0;         // m, flat ground height (the simulator's terrain)
};

// Gimbal stabilization time constants, s.
constexpr double kGimbalAttitudeTau = 2.0;
constexpr double kGimbalAimTau = 1.0;
// Peak turn rate of the swing from one target to the next.
constexpr double kSwingPeakDegPerS = 20.0;
// Where to look with no target: this far below the horizon, straight ahead.
constexpr double kIdleDepressionDeg = 45.0;
// Never aim steeper than this: near straight down, a small bank needs a huge
// pan, faster than the gimbal can turn, and the picture spins.
constexpr double kMaxDepressionDeg = 75.0;

struct Pixel {
    double u = 0.0, v = 0.0;
};

double focalPx(const CameraConfig& c);

// Attitude quaternion, body (x forward, y left, z up) to world (ENU), from
// compass heading, flight path angle (nose up positive) and bank (right wing
// down positive).
Quat attitudeQuat(double heading, double gamma, double bank);
// Camera optical frame to world, for a body attitude and gimbal angles: pan
// clockwise from the nose (seen from above), tilt down from the horizon, roll
// about the lens (the picture's right edge turning toward its bottom edge).
Quat cameraQuat(const Quat& body, double pan, double tilt, double roll = 0.0);
// Roll that keeps the horizon level for a body attitude, pan and tilt.
double levelRoll(const Quat& body, double pan, double tilt);
// Gimbal angles that point the lens from `from` at `to`, given the body
// attitude. Tilt is limited to -20..90 deg (the ball can't look up past that).
void pointGimbal(const Quat& body, const Vec3& from, const Vec3& to, double& pan, double& tilt);
// Pixel of a world point. False if it is behind the lens or outside the image.
bool projectToPixel(const CameraConfig& c, const Vec3& camPos, const Quat& camToWorld, const Vec3& point, Pixel& px);
// World ray (not normalized) through a pixel.
Vec3 pixelRay(const CameraConfig& c, const Quat& camToWorld, const Pixel& px);
// Where the ray through a pixel meets flat ground at `groundZ`. False if the
// ray doesn't point down.
bool pixelToGround(const CameraConfig& c, const Vec3& camPos, const Quat& camToWorld, const Pixel& px,
                   double groundZ, Vec3& ground);

// Where the targets really are: each cue (waypoint) plus a random offset of
// cueSigma per axis, on the ground. Same seed, same targets.
std::vector<Vec3> cameraTruth(const std::vector<Vec3>& cues, const CameraConfig& c, std::uint32_t seed);

// What one aircraft has worked out about one target.
struct TargetTrack {
    double sumW = 0.0, sumE = 0.0, sumN = 0.0;
    int sightings = 0;
    double evidence = 0.0;  // searches: for (+) or against (-) this being the hiker
    void add(double e, double n, double w) {
        sumW += w;
        sumE += w * e;
        sumN += w * n;
        ++sightings;
    }
    void merge(const TargetTrack& o) {
        sumW += o.sumW;
        sumE += o.sumE;
        sumN += o.sumN;
        sightings += o.sightings;
    }
    bool located() const { return sightings > 0; }
    double e() const { return sumE / sumW; }
    double n() const { return sumN / sumW; }
};

struct LocatedTarget {
    Vec3 cue, truth;
    bool located = false;
    Vec3 estimate;
    int sightings = 0;
    double error = 0.0;     // m, horizontal, estimate vs truth
    double cueError = 0.0;  // m, how far off the report was
};

std::vector<LocatedTarget> summarizeTracks(const std::vector<Vec3>& cues, const std::vector<Vec3>& truth,
                                           const std::vector<TargetTrack>& tracks);

}  // namespace lettuce
