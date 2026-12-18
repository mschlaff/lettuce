#include "lettuce/camera.hpp"

#include <cmath>

#include "lettuce/rng.hpp"

namespace lettuce {

namespace {

// Optical frame (x right, y down, z along the lens) to gimbal frame (x along
// the lens, y left, z up): the rotation with columns (0,-1,0), (0,0,-1), (1,0,0).
constexpr Quat kOpticalToGimbal{0.5, -0.5, 0.5, -0.5};

}  // namespace

double focalPx(const CameraConfig& c) { return 0.5 * c.widthPx / std::tan(deg2rad(c.hfovDeg) / 2.0); }

Quat attitudeQuat(double heading, double gamma, double bank) {
    // ENU yaw is counter-clockwise from East: yaw = pi/2 - compass heading.
    const Quat yaw = Quat::fromAxisAngle({0, 0, 1}, kPi / 2.0 - heading);
    const Quat pitch = Quat::fromAxisAngle({0, 1, 0}, -gamma);  // nose up
    const Quat roll = Quat::fromAxisAngle({1, 0, 0}, bank);     // right wing down
    return (yaw * pitch * roll).normalized();
}

Quat cameraQuat(const Quat& body, double pan, double tilt, double roll) {
    const Quat qPan = Quat::fromAxisAngle({0, 0, 1}, -pan);   // clockwise seen from above
    const Quat qTilt = Quat::fromAxisAngle({0, 1, 0}, tilt);  // about the left axis: lens down
    const Quat qRoll = Quat::fromAxisAngle({0, 0, 1}, roll);  // about the lens
    return body * qPan * qTilt * kOpticalToGimbal * qRoll;
}

double levelRoll(const Quat& body, double pan, double tilt) {
    const Quat cam = cameraQuat(body, pan, tilt);
    const Vec3 right = cam.rotate({1.0, 0.0, 0.0});
    const Vec3 down = cam.rotate({0.0, 1.0, 0.0});
    return std::atan2(right.z, -down.z);
}

void pointGimbal(const Quat& body, const Vec3& from, const Vec3& to, double& pan, double& tilt) {
    const Vec3 d = body.conj().rotate(to - from);
    pan = std::atan2(-d.y, d.x);
    tilt = clamp(std::atan2(-d.z, std::hypot(d.x, d.y)), deg2rad(-20.0), deg2rad(90.0));
}

bool projectToPixel(const CameraConfig& c, const Vec3& camPos, const Quat& camToWorld, const Vec3& point, Pixel& px) {
    const Vec3 p = camToWorld.conj().rotate(point - camPos);
    if (p.z <= 0.0) return false;
    const double f = focalPx(c);
    px.u = 0.5 * c.widthPx + f * p.x / p.z;
    px.v = 0.5 * c.heightPx + f * p.y / p.z;
    return px.u >= 0.0 && px.u < c.widthPx && px.v >= 0.0 && px.v < c.heightPx;
}

Vec3 pixelRay(const CameraConfig& c, const Quat& camToWorld, const Pixel& px) {
    const double f = focalPx(c);
    return camToWorld.rotate({(px.u - 0.5 * c.widthPx) / f, (px.v - 0.5 * c.heightPx) / f, 1.0});
}

bool pixelToGround(const CameraConfig& c, const Vec3& camPos, const Quat& camToWorld, const Pixel& px,
                   double groundZ, Vec3& ground) {
    const Vec3 r = pixelRay(c, camToWorld, px);
    if (r.z >= 0.0) return false;
    const double t = (groundZ - camPos.z) / r.z;
    ground = {camPos.x + t * r.x, camPos.y + t * r.y, groundZ};
    return true;
}

std::vector<Vec3> cameraTruth(const std::vector<Vec3>& cues, const CameraConfig& c, std::uint32_t seed) {
    Rng rng(seed ^ 0x7A26E7u);
    std::vector<Vec3> truth;
    for (const Vec3& q : cues) {
        const double de = rng.gaussian();
        const double dn = rng.gaussian();
        truth.push_back({q.x + c.cueSigma * de, q.y + c.cueSigma * dn, c.groundAlt});
    }
    return truth;
}

std::vector<LocatedTarget> summarizeTracks(const std::vector<Vec3>& cues, const std::vector<Vec3>& truth,
                                           const std::vector<TargetTrack>& tracks) {
    std::vector<LocatedTarget> out;
    for (std::size_t i = 0; i < cues.size(); ++i) {
        LocatedTarget l;
        l.cue = cues[i];
        l.truth = truth[i];
        l.cueError = std::hypot(cues[i].x - truth[i].x, cues[i].y - truth[i].y);
        if (i < tracks.size() && tracks[i].located()) {
            l.located = true;
            l.estimate = {tracks[i].e(), tracks[i].n(), truth[i].z};
            l.sightings = tracks[i].sightings;
            l.error = std::hypot(l.estimate.x - truth[i].x, l.estimate.y - truth[i].y);
        }
        out.push_back(l);
    }
    return out;
}

}  // namespace lettuce
