#pragma once
// Seeded random numbers for sensor noise and gusts.
//
// mulberry32 is tiny and uses only 32-bit integer operations, so the
// browser engine (web/engine.js) reproduces it bit for bit with Math.imul.
// Same seed, same noise, in both engines.

#include <cmath>
#include <cstdint>

#include "lettuce/math.hpp"

namespace lettuce {

class Rng {
public:
    explicit Rng(std::uint32_t seed = 1) : state_(seed) {}

    std::uint32_t nextU32() {
        state_ += 0x6D2B79F5u;
        std::uint32_t t = state_;
        t = (t ^ (t >> 15)) * (t | 1u);
        t = (t + (t ^ (t >> 7)) * (t | 61u)) ^ t;
        return t ^ (t >> 14);
    }

    // Uniform in (0, 1); never exactly 0, so log() below is safe.
    double uniform() { return (static_cast<double>(nextU32()) + 0.5) / 4294967296.0; }

    // Standard normal via Box-Muller. Uses two uniforms per call and keeps
    // no spare value, which keeps the draw order trivial to mirror.
    double gaussian() {
        const double u1 = uniform();
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
    }

private:
    std::uint32_t state_;
};

}  // namespace lettuce
