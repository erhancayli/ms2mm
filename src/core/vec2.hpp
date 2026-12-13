// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm: small 2D vector type for the planar (top-down) cell model.
// Units: metres and metres per second unless a name says otherwise.
#pragma once

#include <cmath>

namespace ms2mm {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

constexpr Vec2 operator+(Vec2 a, Vec2 b) { return Vec2{a.x + b.x, a.y + b.y}; }
constexpr Vec2 operator-(Vec2 a, Vec2 b) { return Vec2{a.x - b.x, a.y - b.y}; }
constexpr Vec2 operator-(Vec2 a) { return Vec2{-a.x, -a.y}; }
constexpr Vec2 operator*(double k, Vec2 a) { return Vec2{k * a.x, k * a.y}; }
constexpr Vec2 operator*(Vec2 a, double k) { return Vec2{k * a.x, k * a.y}; }

constexpr double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
constexpr double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
constexpr double norm2(Vec2 a) { return dot(a, a); }
inline double norm(Vec2 a) { return std::sqrt(norm2(a)); }

// Rotates a vector by +90 degrees.
constexpr Vec2 perp(Vec2 a) { return Vec2{-a.y, a.x}; }

// Unit vector at the given angle (radians, counter-clockwise from +x).
inline Vec2 unit_from_angle(double rad) { return Vec2{std::cos(rad), std::sin(rad)}; }

}  // namespace ms2mm
