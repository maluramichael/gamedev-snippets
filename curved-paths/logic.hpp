// The geometry behind curved-paths, no SDL. A road is a centre line plus an offset on both sides. Two ways to make the
// centre line: a quadratic Bezier curve and a circular arc. What differs is what the road needs from it:
//   offsets    a point at a fixed distance to the left of the centre line, at every position along it
//   distances  how far along the road a position is, and which position belongs to a given distance
// A circular arc answers both in closed form. A Bezier curve answers neither exactly, so it is sampled into short
// segments, and the segments give a table from distance to the curve parameter t.
//
// A third part answers a different question: which line through the road is the fastest. A car cannot corner faster than
// sqrt(aLat * radius), so a wider radius is a higher speed, and the shortest way is not the fastest. The line is searched
// as one lateral offset per sample of the road, inside the width the car may use.
//
// Coordinates are plain doubles. "Left" is the normal (-y, x); whether that looks left or right on screen depends on
// the y axis, the logic does not care.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace cp {

inline constexpr double kEps = 1e-9;
inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kMaxHalfTurn = 2.6;   // rad: an arc needs the end point within this angle of the start tangent
inline constexpr double kLineAngle = 1e-4;    // rad: flatter than this is a line, the circle would be gigantic
inline constexpr double kMiterLimit = 6.0;    // longest allowed miter, as a multiple of the offset

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double length(Vec2 v) { return std::sqrt(dot(v, v)); }
inline Vec2 leftNormal(Vec2 v) { return {-v.y, v.x}; }

/// Unit vector of `v`, or `fallback` when `v` has no direction. Every normalize in this file goes through here.
inline Vec2 normalizedOr(Vec2 v, Vec2 fallback) {
    const double len = length(v);
    return len > kEps ? v * (1.0 / len) : fallback;
}

// ---------------------------------------------------------------------------------------------------------------
// Distances to polylines, used to measure how wide a road really is.

inline double distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const double l2 = dot(ab, ab);
    if (l2 < kEps * kEps) return length(p - a);
    const double t = std::clamp(dot(p - a, ab) / l2, 0.0, 1.0);
    return length(p - (a + ab * t));
}

inline double distanceToPolyline(Vec2 p, const std::vector<Vec2>& line) {
    if (line.empty()) return std::numeric_limits<double>::infinity();
    if (line.size() == 1) return length(p - line[0]);
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < line.size(); ++i) best = std::min(best, distanceToSegment(p, line[i], line[i + 1]));
    return best;
}

/// The largest deviation of an edge from "exactly `halfWidth` away from the centre line", looking at the vertices and at
/// the middle of every segment (a coarse edge cuts corners between its vertices).
inline double maxWidthError(const std::vector<Vec2>& edge, const std::vector<Vec2>& centre, double halfWidth) {
    if (edge.empty() || centre.empty()) return 0.0;
    double worst = 0.0;
    for (std::size_t i = 0; i < edge.size(); ++i) {
        worst = std::max(worst, std::fabs(distanceToPolyline(edge[i], centre) - halfWidth));
        if (i + 1 < edge.size()) {
            const Vec2 mid = (edge[i] + edge[i + 1]) * 0.5;
            worst = std::max(worst, std::fabs(distanceToPolyline(mid, centre) - halfWidth));
        }
    }
    return worst;
}

// ---------------------------------------------------------------------------------------------------------------
// Quadratic Bezier curve.

struct Bezier {
    Vec2 p0, c, p1;
};

inline Vec2 bezierPoint(const Bezier& b, double t) {
    const double u = 1.0 - t;
    return b.p0 * (u * u) + b.c * (2.0 * u * t) + b.p1 * (t * t);
}

/// dB/dt. Its length is the speed of a point that moves with t at a constant rate, and that speed is not constant.
inline Vec2 bezierDerivative(const Bezier& b, double t) { return (b.c - b.p0) * (2.0 * (1.0 - t)) + (b.p1 - b.c) * (2.0 * t); }

/// Unit tangent. The derivative is zero where the control point sits on an end point, then the chord is the best guess.
inline Vec2 bezierTangent(const Bezier& b, double t) { return normalizedOr(bezierDerivative(b, t), normalizedOr(b.p1 - b.p0, {1.0, 0.0})); }

inline Vec2 bezierNormal(const Bezier& b, double t) { return leftNormal(bezierTangent(b, t)); }

/// The exact offset: a step of `d` along the normal at this very t. The result is not a Bezier curve.
inline Vec2 bezierOffsetPoint(const Bezier& b, double t, double d) { return bezierPoint(b, t) + bezierNormal(b, t) * d; }

/// The easy offset: shift the two end points along their normals and meet the shifted control lines in a corner. The
/// result is a Bezier curve again, which is why it is tempting, and it is the wrong width in between.
inline Bezier offsetControlPoints(const Bezier& b, double d) {
    const Vec2 chord = normalizedOr(b.p1 - b.p0, {1.0, 0.0});
    const Vec2 n0 = leftNormal(normalizedOr(b.c - b.p0, chord));
    const Vec2 n1 = leftNormal(normalizedOr(b.p1 - b.c, chord));
    Vec2 shift = n0;
    const Vec2 sum = n0 + n1;
    if (length(sum) > kEps) {
        const Vec2 m = normalizedOr(sum, n0);
        const double cosHalf = dot(m, n0);  // cos of half the turn at the control point
        shift = m * std::min(cosHalf > kEps ? 1.0 / cosHalf : kMiterLimit, kMiterLimit);
    }
    return {b.p0 + n0 * d, b.c + shift * d, b.p1 + n1 * d};
}

inline int clampSegments(int n) { return std::max(n, 1); }

inline std::vector<Vec2> bezierPolyline(const Bezier& b, int segments) {
    const int n = clampSegments(segments);
    std::vector<Vec2> out;
    out.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) out.push_back(bezierPoint(b, static_cast<double>(i) / n));
    return out;
}

inline std::vector<Vec2> offsetPolyline(const Bezier& b, int segments, double d) {
    const int n = clampSegments(segments);
    std::vector<Vec2> out;
    out.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) out.push_back(bezierOffsetPoint(b, static_cast<double>(i) / n, d));
    return out;
}

/// Cumulative length of the polyline through t = i / n. The Bezier curve has no usable closed form for this, so the
/// table is also the answer to "which t is d units along the road".
struct LengthTable {
    std::vector<double> cum;  // cum[i] = length of the curve from t = 0 to t = i / n, cum[0] = 0
    double total() const { return cum.empty() ? 0.0 : cum.back(); }
};

inline LengthTable makeLengthTable(const Bezier& b, int segments) {
    const int n = clampSegments(segments);
    LengthTable table;
    table.cum.reserve(static_cast<std::size_t>(n) + 1);
    table.cum.push_back(0.0);
    Vec2 prev = bezierPoint(b, 0.0);
    for (int i = 1; i <= n; ++i) {
        const Vec2 p = bezierPoint(b, static_cast<double>(i) / n);
        table.cum.push_back(table.cum.back() + length(p - prev));
        prev = p;
    }
    return table;
}

/// The t that lies `s` units along the road, found by binary search and linear interpolation inside the segment.
inline double tAtDistance(const LengthTable& table, double s) {
    const double total = table.total();
    if (table.cum.size() < 2 || total < kEps) return 0.0;
    s = std::clamp(s, 0.0, total);
    const auto it = std::lower_bound(table.cum.begin(), table.cum.end(), s);
    const std::size_t i = static_cast<std::size_t>(it - table.cum.begin());
    if (i == 0) return 0.0;
    const double span = table.cum[i] - table.cum[i - 1];
    const double frac = span > 0.0 ? (s - table.cum[i - 1]) / span : 0.0;
    return (static_cast<double>(i - 1) + frac) / static_cast<double>(table.cum.size() - 1);
}

struct SpeedRange {
    double min = 0.0;
    double max = 0.0;
};

/// Smallest and largest |dB/dt| over t = i / n: how unevenly a car that steps t at a constant rate drives.
inline SpeedRange bezierSpeedRange(const Bezier& b, int samples) {
    const int n = clampSegments(samples);
    SpeedRange r{std::numeric_limits<double>::infinity(), 0.0};
    for (int i = 0; i <= n; ++i) {
        const double v = length(bezierDerivative(b, static_cast<double>(i) / n));
        r.min = std::min(r.min, v);
        r.max = std::max(r.max, v);
    }
    return r;
}

// ---------------------------------------------------------------------------------------------------------------
// Circular arc (or a line, the arc with an infinite radius).

struct Arc {
    bool valid = false;      // false: no circle fits (the end point lies behind the start)
    bool line = false;       // straight; also a chord of length zero
    bool collapsed = false;  // an offset whose radius reached zero or below
    Vec2 p0, p1;
    Vec2 dir{1.0, 0.0};      // unit tangent at the start
    Vec2 center;
    double radius = 0.0;
    double startAngle = 0.0;
    double sweep = 0.0;      // signed, positive turns left
    double length = 0.0;
};

/// The arc that starts in `p0` heading along `tangent` and ends in `p1`. With phi the angle from the tangent to the
/// chord, the turn is 2 phi, the curvature is 2 sin(phi) / |chord|, and the length is radius times angle.
inline Arc makeArc(Vec2 p0, Vec2 tangent, Vec2 p1) {
    Arc a;
    a.p0 = p0;
    a.p1 = p1;
    const Vec2 d = p1 - p0;
    const double chord = length(d);
    a.dir = normalizedOr(tangent, normalizedOr(d, {1.0, 0.0}));
    if (chord < kEps) {
        a.valid = true;
        a.line = true;
        return a;
    }
    const double phi = std::atan2(cross(a.dir, d), dot(a.dir, d));
    if (std::fabs(phi) > kMaxHalfTurn) return a;
    a.valid = true;
    if (std::fabs(phi) < kLineAngle) {
        a.line = true;
        a.length = chord;
        return a;
    }
    const double kappa = 2.0 * std::sin(phi) / chord;
    a.radius = 1.0 / std::fabs(kappa);
    a.center = p0 + leftNormal(a.dir) * (1.0 / kappa);
    a.sweep = 2.0 * phi;
    const Vec2 r = p0 - a.center;
    a.startAngle = std::atan2(r.y, r.x);
    a.length = a.radius * std::fabs(a.sweep);
    return a;
}

inline Vec2 arcPoint(const Arc& a, double u) {
    if (a.line) return a.p0 + (a.p1 - a.p0) * u;
    const double angle = a.startAngle + a.sweep * u;
    return a.center + Vec2{std::cos(angle), std::sin(angle)} * a.radius;
}

inline Vec2 arcTangent(const Arc& a, double u) {
    if (a.line) return normalizedOr(a.p1 - a.p0, a.dir);
    const double angle = a.startAngle + a.sweep * u;
    const double dir = a.sweep >= 0.0 ? 1.0 : -1.0;
    return Vec2{-std::sin(angle), std::cos(angle)} * dir;
}

inline Vec2 arcNormal(const Arc& a, double u) { return leftNormal(arcTangent(a, u)); }

inline Vec2 arcOffsetPoint(const Arc& a, double u, double d) { return arcPoint(a, u) + arcNormal(a, u) * d; }

/// The offset curve of an arc is an arc around the same centre: only the radius changes. Left of a left turn is the
/// inside, so the radius shrinks; once it reaches zero the edge has collapsed into the centre.
inline Arc offsetArc(const Arc& a, double d) {
    Arc o = a;
    if (!a.valid) return o;
    if (a.line) {
        const Vec2 shift = leftNormal(arcTangent(a, 0.0)) * d;
        o.p0 = a.p0 + shift;
        o.p1 = a.p1 + shift;
        return o;
    }
    const double side = a.sweep > 0.0 ? 1.0 : -1.0;
    const double r = a.radius - side * d;
    o.collapsed = r <= kEps;
    o.radius = std::max(r, 0.0);
    o.length = o.radius * std::fabs(a.sweep);
    o.p0 = arcPoint(o, 0.0);
    o.p1 = arcPoint(o, 1.0);
    return o;
}

/// The position at distance `s` along the arc: distance divided by radius is the angle. No table.
inline Vec2 arcPointAtDistance(const Arc& a, double s) {
    const double u = a.length > kEps ? std::clamp(s / a.length, 0.0, 1.0) : 0.0;
    return arcPoint(a, u);
}

/// The distance along the arc of the point nearest to `p`: its angle round the centre times the radius, clamped to the
/// ends of the arc.
inline double arcDistanceOf(const Arc& a, Vec2 p) {
    if (a.length < kEps) return 0.0;
    if (a.line) return std::clamp(dot(p - a.p0, arcTangent(a, 0.0)), 0.0, a.length);
    const Vec2 v = p - a.center;
    if (length(v) < kEps) return 0.0;
    const double side = a.sweep >= 0.0 ? 1.0 : -1.0;
    const double twoPi = 2.0 * kPi;
    double delta = std::fmod((std::atan2(v.y, v.x) - a.startAngle) * side, twoPi);
    if (delta < 0.0) delta += twoPi;
    const double span = std::fabs(a.sweep);
    if (delta <= span) return delta * a.radius;
    return (delta - span) < (twoPi - delta) ? a.length : 0.0;  // off the end: nearer to the end or to the start
}

inline std::vector<Vec2> arcPolyline(const Arc& a, int segments) {
    if (!a.valid || a.collapsed) return {};
    const int n = clampSegments(segments);
    std::vector<Vec2> out;
    out.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) out.push_back(arcPoint(a, static_cast<double>(i) / n));
    return out;
}

// ---------------------------------------------------------------------------------------------------------------
// Racing line: the fastest way through a road of a given width.

/// A road sampled at equal distances: points on the centre line and the left normal at each of them.
struct RoadSamples {
    std::vector<Vec2> centre;
    std::vector<Vec2> normal;
};

/// n + 1 samples of the Bezier curve at equal distances along it (through a fine length table, not equal steps of t).
inline RoadSamples roadSamples(const Bezier& b, int n) {
    n = clampSegments(n);
    RoadSamples s;
    const LengthTable table = makeLengthTable(b, 256);
    for (int i = 0; i <= n; ++i) {
        const double t = tAtDistance(table, table.total() * static_cast<double>(i) / n);
        s.centre.push_back(bezierPoint(b, t));
        s.normal.push_back(bezierNormal(b, t));
    }
    return s;
}

/// n + 1 samples of the arc. The angle already is the distance, so equal steps of u are equal steps along the road.
/// An arc that does not exist gives no samples.
inline RoadSamples roadSamples(const Arc& a, int n) {
    RoadSamples s;
    if (!a.valid) return s;
    n = clampSegments(n);
    for (int i = 0; i <= n; ++i) {
        const double u = static_cast<double>(i) / n;
        s.centre.push_back(arcPoint(a, u));
        s.normal.push_back(arcNormal(a, u));
    }
    return s;
}

/// The road with a straight run-in before the start and a straight run-out after the end, as long as `pad` (rounded to
/// whole sample spacings). A corner is never driven on its own: the line through it depends on where the car comes from
/// and where it goes, and the car comes from, and goes to, a straight in the direction of the road.
inline RoadSamples withRunIn(const RoadSamples& road, double pad) {
    const std::size_t n = std::min(road.centre.size(), road.normal.size());
    if (n < 2 || pad < kEps) return road;
    const double spacing = length(road.centre[1] - road.centre[0]);
    if (spacing < kEps) return road;
    const int k = std::max(1, static_cast<int>(std::lround(pad / spacing)));
    const Vec2 tin = normalizedOr(road.centre[1] - road.centre[0], {1.0, 0.0});
    const Vec2 tout = normalizedOr(road.centre[n - 1] - road.centre[n - 2], {1.0, 0.0});
    RoadSamples out;
    for (int j = k; j >= 1; --j) {
        out.centre.push_back(road.centre.front() - tin * (spacing * j));
        out.normal.push_back(road.normal.front());
    }
    out.centre.insert(out.centre.end(), road.centre.begin(), road.centre.begin() + static_cast<std::ptrdiff_t>(n));
    out.normal.insert(out.normal.end(), road.normal.begin(), road.normal.begin() + static_cast<std::ptrdiff_t>(n));
    for (int j = 1; j <= k; ++j) {
        out.centre.push_back(road.centre[n - 1] + tout * (spacing * j));
        out.normal.push_back(road.normal[n - 1]);
    }
    return out;
}

/// The car: how fast it may go and how hard it may turn, accelerate and brake. Units are px and seconds.
struct RaceParams {
    double vMax = 320.0;    // top speed on a straight
    double aLat = 500.0;    // sideways acceleration the tyres hold: the corner speed is sqrt(aLat * radius)
    double aAccel = 300.0;  // forward acceleration
    double aBrake = 500.0;  // braking deceleration
};

/// Curvature of the circle through three points (Menger): 2 * cross / (|ab| |bc| |ca|). Zero for a straight line and
/// whenever two of the points coincide.
inline double mengerCurvature(Vec2 a, Vec2 b, Vec2 c) {
    const double ab = length(b - a);
    const double bc = length(c - b);
    const double ca = length(a - c);
    const double den = ab * bc * ca;
    if (den < kEps) return 0.0;
    return 2.0 * cross(b - a, c - b) / den;
}

inline double cornerSpeed(double curvature, const RaceParams& p) {
    const double k = std::fabs(curvature);
    return k < kEps ? p.vMax : std::min(p.vMax, std::sqrt(p.aLat / k));
}

/// How a car drives a polyline: speed at every point and the cumulative time to get there.
struct Profile {
    std::vector<double> speed;
    std::vector<double> time;  // time[0] = 0
    double length = 0.0;
    double total = 0.0;
};

/// The corner speed at every point, then two passes so that the car never accelerates or brakes harder than it can:
/// forward (acceleration), backward (braking before the corner). Time per segment is length / mean speed. The car
/// starts at the speed the first corner allows (a flying start), so every line is measured the same way.
inline Profile driveProfile(const std::vector<Vec2>& pts, const RaceParams& p) {
    Profile out;
    const std::size_t n = pts.size();
    if (n < 2) {
        out.speed.assign(n, 0.0);
        out.time.assign(n, 0.0);
        return out;
    }
    std::vector<double> ds(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        ds[i] = length(pts[i + 1] - pts[i]);
        out.length += ds[i];
    }
    out.speed.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        // End points borrow the curvature of their neighbour.
        const std::size_t k = std::clamp<std::size_t>(i, 1, n >= 3 ? n - 2 : 1);
        const double kappa = n >= 3 ? mengerCurvature(pts[k - 1], pts[k], pts[k + 1]) : 0.0;
        out.speed[i] = cornerSpeed(kappa, p);
    }
    for (std::size_t i = 0; i + 1 < n; ++i) out.speed[i + 1] = std::min(out.speed[i + 1], std::sqrt(out.speed[i] * out.speed[i] + 2.0 * p.aAccel * ds[i]));
    for (std::size_t i = n - 1; i > 0; --i) out.speed[i - 1] = std::min(out.speed[i - 1], std::sqrt(out.speed[i] * out.speed[i] + 2.0 * p.aBrake * ds[i - 1]));
    out.time.assign(n, 0.0);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const double v = 0.5 * (out.speed[i] + out.speed[i + 1]);
        out.time[i + 1] = out.time[i] + (ds[i] > kEps && v > kEps ? ds[i] / v : 0.0);
    }
    out.total = out.time.back();
    return out;
}

/// The points at lateral offsets `d` (left is positive) from the centre line.
inline std::vector<Vec2> lineAt(const RoadSamples& road, const std::vector<double>& d) {
    std::vector<Vec2> out;
    const std::size_t n = std::min({road.centre.size(), road.normal.size(), d.size()});
    out.reserve(n);
    for (std::size_t i = 0; i < n; ++i) out.push_back(road.centre[i] + road.normal[i] * d[i]);
    return out;
}

/// Where the car is `t` seconds after the start. Before the start it stands at the start, after the finish at the end.
inline Vec2 pointAtTime(const std::vector<Vec2>& pts, const Profile& prof, double t) {
    if (pts.empty() || prof.time.size() != pts.size()) return {};
    if (pts.size() == 1 || t <= 0.0) return pts.front();
    if (t >= prof.time.back()) return pts.back();
    const auto it = std::upper_bound(prof.time.begin(), prof.time.end(), t);
    const std::size_t i = static_cast<std::size_t>(it - prof.time.begin());  // prof.time[i - 1] <= t < prof.time[i]
    const double span = prof.time[i] - prof.time[i - 1];
    const double f = span > kEps ? (t - prof.time[i - 1]) / span : 0.0;
    return pts[i - 1] + (pts[i] - pts[i - 1]) * f;
}

/// Unit direction of travel at time `t`.
inline Vec2 directionAtTime(const std::vector<Vec2>& pts, const Profile& prof, double t) {
    if (pts.size() < 2 || prof.time.size() != pts.size()) return {1.0, 0.0};
    const auto it = std::upper_bound(prof.time.begin(), prof.time.end(), std::clamp(t, 0.0, prof.time.back()));
    std::size_t i = static_cast<std::size_t>(it - prof.time.begin());
    i = std::clamp<std::size_t>(i, 1, pts.size() - 1);
    return normalizedOr(pts[i] - pts[i - 1], {1.0, 0.0});
}

/// The shortest way through the road: every point moves to the middle of its two neighbours, kept inside the width.
/// This is a taut string. The two ends are free to slide across the road, so the shortest line hugs the inside.
inline std::vector<double> shortestOffsets(const RoadSamples& road, double halfWidth) {
    const std::size_t n = std::min(road.centre.size(), road.normal.size());
    std::vector<double> d(n, 0.0);
    if (n < 2) return d;
    const double w = std::max(halfWidth, 0.0);
    std::vector<Vec2> pts = lineAt(road, d);
    for (int sweep = 0; sweep < 800; ++sweep) {
        double moved = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            // An end point has one neighbour: the shortest it can be is the foot of the perpendicular from that neighbour.
            const Vec2 mid = i == 0 ? pts[1] : i + 1 == n ? pts[n - 2] : (pts[i - 1] + pts[i + 1]) * 0.5;
            const double target = std::clamp(dot(mid - road.centre[i], road.normal[i]), -w, w);
            moved = std::max(moved, std::fabs(target - d[i]));
            d[i] = target;
            pts[i] = road.centre[i] + road.normal[i] * target;
        }
        if (moved < 1e-7) break;
    }
    return d;
}

/// Lateral offsets for `n` samples from a few knot values, smoothly (Catmull-Rom) and clamped to the road width. The knots sit
/// at equal fractions of the way along the road. A line made of a handful of knots has no kinks, so the search for the
/// fast one cannot get stuck on a single point that pokes out.
inline std::vector<double> offsetsFromKnots(const std::vector<double>& knots, std::size_t n, double halfWidth) {
    std::vector<double> d(n, 0.0);
    const std::size_t k = knots.size();
    if (n == 0 || k == 0) return d;
    const double w = std::max(halfWidth, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        if (k == 1 || n == 1) {
            d[i] = std::clamp(knots[0], -w, w);
            continue;
        }
        const double pos = static_cast<double>(i) / static_cast<double>(n - 1) * static_cast<double>(k - 1);
        const std::size_t s = std::min(static_cast<std::size_t>(pos), k - 2);
        const double f = pos - static_cast<double>(s);
        const double p0 = knots[s > 0 ? s - 1 : 0];
        const double p1 = knots[s];
        const double p2 = knots[s + 1];
        const double p3 = knots[s + 2 < k ? s + 2 : k - 1];
        const double v = 0.5 * ((2.0 * p1) + (-p0 + p2) * f + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * f * f + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * f * f * f);
        d[i] = std::clamp(v, -w, w);
    }
    return d;
}

/// Searches the fastest line one sweep at a time, so a demo can spread the work over frames and show the line settling.
/// The line is a smooth curve through a few lateral knots. The lap time is the real one (corner speeds plus the
/// acceleration and braking passes), so the search sees what a late apex buys: a wider exit is more speed on the
/// straight behind it. Every sweep tries a few positions for each knot and keeps a move only if the lap time drops, so
/// the result is never slower than the start. It starts from the best of a few simple lines (centre, hugging either
/// edge, out-in-out either way). A heuristic: it finds a good line, not a proof of the best one.
class LineSolver {
public:
    static constexpr std::size_t kKnots = 9;
    static constexpr int kWideSweeps = 6;   // sweeps that look across the whole width
    static constexpr int kSweeps = 22;      // then narrower sweeps around the current knot
    static constexpr int kCandidates = 11;

    void reset(const RoadSamples& road, double halfWidth, const RaceParams& p) {
        road_ = road;
        params_ = p;
        const std::size_t n = std::min(road_.centre.size(), road_.normal.size());
        road_.centre.resize(n);
        road_.normal.resize(n);
        w_ = std::max(halfWidth, 0.0);
        sweep_ = 0;
        knots_.assign(kKnots, 0.0);
        d_.assign(n, 0.0);
        pts_ = lineAt(road_, d_);
        time_ = driveProfile(pts_, params_).total;
        if (n < 3 || w_ < kEps) {
            sweep_ = kSweeps + 1;
            return;
        }
        std::vector<std::vector<double>> starts{knots_, std::vector<double>(kKnots, w_), std::vector<double>(kKnots, -w_)};
        // Out-in-out: wide at both ends, the inside at the apex in the middle, once for each side.
        const std::vector<double> shape{-1.0, -0.8, -0.2, 0.7, 1.0, 0.7, -0.2, -0.8, -1.0};
        for (const double side : {1.0, -1.0}) {
            std::vector<double> k(kKnots);
            for (std::size_t i = 0; i < kKnots; ++i) k[i] = shape[i] * w_ * side;
            starts.push_back(k);
        }
        // The taut string, sampled at the knots: the shortest line is a good start and the fast line is never slower than it.
        {
            const std::vector<double> sd = shortestOffsets(road_, w_);
            std::vector<double> k(kKnots);
            for (std::size_t i = 0; i < kKnots; ++i) k[i] = sd[i * (n - 1) / (kKnots - 1)];
            starts.push_back(k);
        }
        for (const std::vector<double>& s : starts) {
            const double time = driveProfile(lineAt(road_, offsetsFromKnots(s, n, w_)), params_).total;
            if (time < time_ - 1e-12) {
                time_ = time;
                knots_ = s;
            }
        }
        d_ = offsetsFromKnots(knots_, n, w_);
        pts_ = lineAt(road_, d_);
    }

    bool done() const { return sweep_ >= kSweeps; }
    const std::vector<double>& offsets() const { return d_; }
    double time() const { return time_; }

    /// One sweep over all knots.
    void step() {
        if (done()) return;
        const bool wide = sweep_ < kWideSweeps;
        const double range = wide ? w_ : w_ * 0.15 * std::pow(0.7, sweep_ - kWideSweeps);
        for (std::size_t k = 0; k < knots_.size(); ++k) {
            const double centre = wide ? 0.0 : knots_[k];
            double best = knots_[k];
            for (int c = 0; c < kCandidates; ++c) {
                const double cand = std::clamp(centre + range * (2.0 * c / (kCandidates - 1) - 1.0), -w_, w_);
                std::vector<double> trial = knots_;
                trial[k] = cand;
                const std::vector<double> d = offsetsFromKnots(trial, d_.size(), w_);
                const double time = driveProfile(lineAt(road_, d), params_).total;
                if (time < time_ - 1e-12) {
                    time_ = time;
                    best = cand;
                }
            }
            knots_[k] = best;
        }
        d_ = offsetsFromKnots(knots_, d_.size(), w_);
        pts_ = lineAt(road_, d_);
        ++sweep_;
    }

private:
    RoadSamples road_;
    RaceParams params_;
    double w_ = 0.0;
    int sweep_ = 0;
    std::vector<double> knots_;
    std::vector<double> d_;
    std::vector<Vec2> pts_;
    double time_ = 0.0;
};

/// The fastest line in one go: the solver run to the end.
inline std::vector<double> fastestOffsets(const RoadSamples& road, double halfWidth, const RaceParams& p) {
    LineSolver solver;
    solver.reset(road, halfWidth, p);
    while (!solver.done()) solver.step();
    return solver.offsets();
}

}  // namespace cp
