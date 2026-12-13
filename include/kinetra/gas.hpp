#pragma once

#include <cmath>

#ifdef __CUDACC__
#define KINETRA_HD __host__ __device__
#else
#define KINETRA_HD
#endif

namespace kinetra {

inline constexpr double gammaGas = 1.4;
inline constexpr double gasR = 287.05;
inline constexpr double cvGas = gasR / (gammaGas - 1);
inline constexpr double cpGas = cvGas + gasR;
inline constexpr double atmosphere = 101325.0;
inline constexpr double roomTemperature = 293.15;

struct Gas {
    double mass{}, momentum{}, energy{}, fresh{};
    KINETRA_HD Gas operator+(Gas b) const { return {mass+b.mass, momentum+b.momentum, energy+b.energy, fresh+b.fresh}; }
    KINETRA_HD Gas operator-(Gas b) const { return {mass-b.mass, momentum-b.momentum, energy-b.energy, fresh-b.fresh}; }
    KINETRA_HD Gas operator*(double s) const { return {mass*s, momentum*s, energy*s, fresh*s}; }
    KINETRA_HD Gas& operator+=(Gas b) { return *this = *this + b; }
};

struct Primitive {
    double rho{}, u{}, p{}, freshFraction{};
    KINETRA_HD double temperature() const { return p / (rho * gasR); }
    KINETRA_HD double soundSpeed() const { return sqrt(gammaGas * p / rho); }
};

KINETRA_HD inline Gas conservative(Primitive w) {
    return {w.rho, w.rho * w.u, w.p / (gammaGas - 1) + 0.5 * w.rho * w.u * w.u,
            w.rho * w.freshFraction};
}

KINETRA_HD inline Primitive primitive(Gas q) {
    const double velocity = q.momentum / q.mass;
    return {q.mass, velocity, (gammaGas - 1) * (q.energy - 0.5 * q.momentum * velocity), q.fresh / q.mass};
}

KINETRA_HD inline bool physical(Gas q) {
    constexpr double limit=1.7976931348623157e308;
    return q.mass > 0 && q.mass <= limit && fabs(q.momentum) <= limit
        && q.energy > 0.5 * q.momentum * q.momentum / q.mass && q.energy <= limit
        && q.fresh >= -1e-10 * q.mass && q.fresh <= (1.0 + 1e-10) * q.mass;
}

KINETRA_HD inline Gas eulerFlux(Primitive w, Gas q) {
    return {q.momentum, q.momentum * w.u + w.p, w.u * (q.energy + w.p), q.momentum * w.freshFraction};
}

KINETRA_HD inline double lower(double a, double b) { return a < b ? a : b; }
KINETRA_HD inline double upper(double a, double b) { return a > b ? a : b; }

KINETRA_HD inline Gas hllc(Primitive left, Primitive right) {
    const Gas l = conservative(left), r = conservative(right);
    const Gas fl = eulerFlux(left, l), fr = eulerFlux(right, r);
    const double al = left.soundSpeed(), ar = right.soundSpeed();
    const double sl = lower(left.u - al, right.u - ar);
    const double sr = upper(left.u + al, right.u + ar);
    if (sl >= 0) return fl;
    if (sr <= 0) return fr;
    const double ml = left.rho * (sl - left.u);
    const double mr = right.rho * (sr - right.u);
    const double middle = (right.p - left.p + ml * left.u - mr * right.u) / (ml - mr);
    if (middle > sl && middle < sr) {
        const bool positive = middle >= 0;
        const Primitive w = positive ? left : right;
        const Gas q = positive ? l : r;
        const double s = positive ? sl : sr;
        const double density = w.rho * (s - w.u) / (s - middle);
        const Gas star{density, density * middle,
            density * (q.energy / w.rho + (middle - w.u) * (middle + w.p / (w.rho * (s - w.u)))),
            density * w.freshFraction};
        if (physical(star)) return (positive ? fl : fr) + (star - q) * s;
    }
    const double rl = sqrt(left.rho), rr = sqrt(right.rho);
    const double u = (rl * left.u + rr * right.u) / (rl + rr);
    const double du = right.u - left.u;
    const double a = sqrt((rl * al * al + rr * ar * ar) / (rl + rr)
                        + (gammaGas - 1) * 0.5 * rl * rr * du * du / ((rl + rr) * (rl + rr)));
    const double lo = lower(sl, u - a), hi = upper(sr, u + a);
    return (fl * hi - fr * lo + (r - l) * (lo * hi)) * (1.0 / (hi - lo));
}

KINETRA_HD inline double minmod(double before, double middle, double after) {
    const double a = 1.5 * (middle - before), b = 1.5 * (after - middle);
    if ((a <= 0 && b >= 0) || (a >= 0 && b <= 0)) return 0;
    const double c = 0.5 * (after - before);
    return c < 0 ? upper(upper(a, b), c) : lower(lower(a, b), c);
}

KINETRA_HD inline Primitive slope(Primitive a, Primitive b, Primitive c) {
    return {minmod(a.rho, b.rho, c.rho), minmod(a.u, b.u, c.u), minmod(a.p, b.p, c.p),
            minmod(a.freshFraction, b.freshFraction, c.freshFraction)};
}

KINETRA_HD inline Primitive reconstruct(Primitive w, Primitive gradient, double offset) {
    return {w.rho + offset * gradient.rho, w.u + offset * gradient.u,
            w.p + offset * gradient.p, w.freshFraction + offset * gradient.freshFraction};
}

// Signed isentropic orifice mass flow (positive from A to B), using upstream stagnation data.
inline double orifice(Primitive a, Primitive b, double effectiveArea) {
    if (effectiveArea == 0) return 0;
    const double g = gammaGas;
    constexpr double criticalRatio = 0.5282817877171742;
    const bool forwards = a.p >= b.p;
    const Primitive upstream = forwards ? a : b;
    const double ratio = upper(criticalRatio, (forwards ? b.p : a.p) / upstream.p);
    const double phi = sqrt(2 * g / (g - 1) * std::pow(ratio, 2 / g)
                           * -std::expm1((g - 1) / g * std::log(ratio)));
    return (forwards ? 1 : -1) * effectiveArea * phi * upstream.p / sqrt(gasR * upstream.temperature());
}

// Incoming characteristic of a compact, unflanged outlet. The matched high
// frequency resistance and low-frequency inertance form a positive-real load.
inline double reflectedPressure(double prior, Primitive inside, Primitive outsideAir,
                                double normal, double radius, double dt) {
    const double speed=outsideAir.soundSpeed();
    const double impedance=outsideAir.rho*speed;
    const double outgoing=0.5*((inside.p-outsideAir.p)+normal*impedance*(inside.u-outsideAir.u));
    const double timeConstant=2*0.6133*radius/speed;
    return prior+(prior+outgoing)*std::expm1(-dt/timeConstant);
}

} // namespace kinetra
