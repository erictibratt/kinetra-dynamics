#pragma once

#include "kinetra/thermo.hpp"

namespace kinetra {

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
    KINETRA_HD double temperature(bool variable = false) const {
        return p / (rho * (variable ? caloricGas(freshFraction).r : gasR));
    }
    KINETRA_HD double gamma(bool variable) const {
        if (!variable) return gammaGas;
        const auto gas = caloricGas(freshFraction);
        return 1 + gas.r / gas.cv(p / (rho * gas.r));
    }
    KINETRA_HD double soundSpeed(bool variable = false) const { return sqrt(gamma(variable) * p / rho); }
    KINETRA_HD double heatCapacity(bool variable) const {
        if (!variable) return cvGas;
        const auto gas = caloricGas(freshFraction);
        return gas.cv(p / (rho * gas.r));
    }
};

KINETRA_HD inline Gas conservative(Primitive w, bool variable = false) {
    double internal = w.p / (gammaGas - 1);
    if (variable) {
        const auto gas = caloricGas(w.freshFraction);
        internal = w.rho * gas.energy(w.p / (w.rho * gas.r));
    }
    return {w.rho, w.rho * w.u, internal + 0.5 * w.rho * w.u * w.u, w.rho * w.freshFraction};
}

KINETRA_HD inline Primitive primitive(Gas q, bool variable = false) {
    const double velocity = q.momentum / q.mass;
    const double internal = q.energy - 0.5 * q.momentum * velocity;
    const double fresh = q.fresh / q.mass;
    if (variable) {
        const auto gas = caloricGas(fresh);
        return {q.mass, velocity, q.mass * gas.r * gas.temperature(internal / q.mass), fresh};
    }
    return {q.mass, velocity, (gammaGas - 1) * internal, fresh};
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

KINETRA_HD inline Gas hllc(Primitive left, Primitive right, bool variable = false) {
    const double al = left.soundSpeed(variable), ar = right.soundSpeed(variable);
    const double sl = lower(left.u - al, right.u - ar);
    const double sr = upper(left.u + al, right.u + ar);
    if (sl >= 0) return eulerFlux(left, conservative(left, variable));
    if (sr <= 0) return eulerFlux(right, conservative(right, variable));
    const double ml = left.rho * (sl - left.u);
    const double mr = right.rho * (sr - right.u);
    const double middle = (right.p - left.p + ml * left.u - mr * right.u) / (ml - mr);
    if (middle > sl && middle < sr) {
        const bool positive = middle >= 0;
        const Primitive w = positive ? left : right;
        const Gas q = conservative(w, variable);
        const double s = positive ? sl : sr;
        const double density = w.rho * (s - w.u) / (s - middle);
        const Gas star{density, density * middle,
            density * (q.energy / w.rho + (middle - w.u) * (middle + w.p / (w.rho * (s - w.u)))),
            density * w.freshFraction};
        if (physical(star)) return eulerFlux(w, q) + (star - q) * s;
    }
    const Gas l = conservative(left, variable), r = conservative(right, variable);
    const Gas fl = eulerFlux(left, l), fr = eulerFlux(right, r);
    const double rl = sqrt(left.rho), rr = sqrt(right.rho);
    const double u = (rl * left.u + rr * right.u) / (rl + rr);
    const double du = right.u - left.u;
    const double gamma = variable ? upper(left.gamma(true), right.gamma(true)) : gammaGas;
    const double a = sqrt((rl * al * al + rr * ar * ar) / (rl + rr)
                        + (gamma - 1) * 0.5 * rl * rr * du * du / ((rl + rr) * (rl + rr)));
    const double lo = lower(sl, u - a), hi = upper(sr, u + a);
    return (fl * hi - fr * lo + (r - l) * (lo * hi)) * (1.0 / (hi - lo));
}

KINETRA_HD inline double minmod(double before, double middle, double after) {
    const double a = 1.5 * (middle - before), b = 1.5 * (after - middle);
    if ((a <= 0 && b >= 0) || (a >= 0 && b <= 0)) return 0;
    const double c = 0.5 * (after - before);
    return c < 0 ? upper(upper(a, b), c) : lower(lower(a, b), c);
}

KINETRA_HD inline Primitive slope(Primitive a, Primitive b, Primitive c, bool variable = false) {
    if (variable) {
        // Limit both partial densities so the reconstruction preserves a
        // pressure-balanced contact and resolves a nearly pure constituent.
        const double freshA=a.rho*a.freshFraction, freshB=b.rho*b.freshFraction, freshC=c.rho*c.freshFraction;
        const double fresh=minmod(freshA,freshB,freshC);
        const double products=minmod(a.rho-freshA,b.rho-freshB,c.rho-freshC);
        return {fresh+products,minmod(a.u,b.u,c.u),minmod(a.p,b.p,c.p),fresh};
    }
    return {minmod(a.rho, b.rho, c.rho), minmod(a.u, b.u, c.u), minmod(a.p, b.p, c.p),
            minmod(a.freshFraction,b.freshFraction,c.freshFraction)};
}

KINETRA_HD inline Primitive reconstruct(Primitive w, Primitive gradient, double offset, bool variable = false) {
    const double density = w.rho + offset * gradient.rho;
    const double fresh = variable ? lower(1,upper(0,(w.rho*w.freshFraction+offset*gradient.freshFraction)/density))
                                  : w.freshFraction + offset * gradient.freshFraction;
    return {density, w.u + offset * gradient.u, w.p + offset * gradient.p, fresh};
}

// Signed isentropic orifice mass flow (positive from A to B), using upstream stagnation data.
inline double orifice(Primitive a, Primitive b, double effectiveArea, bool variable = false) {
    if (effectiveArea == 0) return 0;
    const bool forwards = a.p >= b.p;
    const Primitive upstream = forwards ? a : b;
    const double g = upstream.gamma(variable);
    const double criticalRatio = variable ? std::pow(2 / (g + 1), g / (g - 1)) : 0.5282817877171742;
    const double pressureRatio = (forwards ? b.p : a.p) / upstream.p;
    const double rt = variable ? upstream.p / upstream.rho : gasR * upstream.temperature();
    if (!variable) {
        // Choked constant-gamma flow: phi is the fixed critical-flow function.
        constexpr double criticalPhi = 0.6847314563772704;
        if (pressureRatio <= criticalRatio)
            return (forwards ? 1 : -1) * effectiveArea * criticalPhi * upstream.p / sqrt(rt);
        const double ratio = pressureRatio;
        const double phi = sqrt(2 * gammaGas / (gammaGas - 1) * std::pow(ratio, 2 / gammaGas)
                               * -std::expm1((gammaGas - 1) / gammaGas * std::log(ratio)));
        return (forwards ? 1 : -1) * effectiveArea * phi * upstream.p / sqrt(rt);
    }
    const double ratio = upper(criticalRatio, pressureRatio);
    const double phi = sqrt(2 * g / (g - 1) * std::pow(ratio, 2 / g)
                           * -std::expm1((g - 1) / g * std::log(ratio)));
    return (forwards ? 1 : -1) * effectiveArea * phi * upstream.p / sqrt(rt);
}

// Momentum flux of HLLC across a reflecting wall. `inside` is the cell adjacent
// to the wall; `pipeOnRight` selects the mirrored ghost ordering used by the
// boundary state. Both states share p and rho, so the contact speed is zero.
KINETRA_HD inline double reflectedWallPressure(Primitive inside, bool pipeOnRight, bool variable = false) {
    const Primitive left{inside.rho, pipeOnRight ? -inside.u : inside.u, inside.p, inside.freshFraction};
    const Primitive right{inside.rho, -left.u, inside.p, inside.freshFraction};
    const double a = left.soundSpeed(variable);
    const double sl = -fabs(left.u) - a;
    const Gas q = conservative(left, variable);
    const double difference = sl - left.u;
    const double density = left.rho * difference / sl;
    const double starEnergy = density * (q.energy / left.rho
        + (0 - left.u) * (0 + left.p / (left.rho * difference)));
    const Gas star{density, 0, starEnergy, density * left.freshFraction};
    if (physical(star)) return eulerFlux(left, q).momentum - q.momentum * sl;
    return hllc(left, right, variable).momentum;
}

// Incoming characteristic of a compact, unflanged outlet. The matched high
// frequency resistance and low-frequency inertance form a positive-real load.
inline double reflectedPressure(double prior, Primitive inside, Primitive outsideAir,
                                double normal, double radius, double dt, bool variable = false) {
    const double speed=outsideAir.soundSpeed(variable);
    const double impedance=outsideAir.rho*speed;
    const double outgoing=0.5*((inside.p-outsideAir.p)+normal*impedance*(inside.u-outsideAir.u));
    const double timeConstant=2*0.6133*radius/speed;
    return prior+(prior+outgoing)*std::expm1(-dt/timeConstant);
}

} // namespace kinetra
