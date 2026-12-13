#pragma once

#include <cmath>

#ifdef __CUDACC__
#define KINETRA_HD __host__ __device__
#else
#define KINETRA_HD
#endif

namespace kinetra {

inline constexpr double gasR = 287.05;
inline constexpr double gammaGas = 1.4;
inline constexpr double cvGas = gasR / (gammaGas - 1);
inline constexpr double cpGas = cvGas + gasR;

// Two sensible-energy curves fitted to dry air and complete gasoline products.
// Linear mass mixing uses the existing fresh-air tracer. Energies share a zero at T = 0.
struct CaloricGas {
    double r;
    double baseCv;
    double rise;
    static constexpr double onset = 430;
    static constexpr double scale = 2150;

    KINETRA_HD double cv(double temperature) const {
        const double x = temperature - onset;
        if (x <= 0) return baseCv;
        const double ratio = scale / (scale + x);
        return baseCv + rise * (1 - ratio * ratio);
    }

    KINETRA_HD double energy(double temperature) const {
        const double x = temperature - onset;
        return baseCv * temperature + (x > 0 ? rise * x * (x / (scale + x)) : 0);
    }

    // Both u(T) and h(T) have the same form with a different linear term.
    KINETRA_HD double temperature(double value, bool enthalpy = false) const {
        const double linear = baseCv + (enthalpy ? r : 0);
        const double shifted = value - linear * onset;
        if (shifted <= 0) return value / linear;
        const double b = linear * scale - shifted;
        const double c = shifted * scale;
        const double discriminant = sqrt(b * b + 4 * (linear + rise) * c);
        const double x = b >= 0 ? 2 * c / (discriminant + b) : (discriminant - b) / (2 * (linear + rise));
        return onset + x;
    }
};

inline constexpr CaloricGas airCaloric{gasR, 717.72150, 366.91281};
inline constexpr CaloricGas productCaloric{289.61, 787.53990, 525.71368};

KINETRA_HD inline CaloricGas caloricGas(double freshFraction) {
    const double fresh = freshFraction < 0 ? 0 : (freshFraction > 1 ? 1 : freshFraction);
    return {productCaloric.r + (airCaloric.r - productCaloric.r) * fresh,
            productCaloric.baseCv + (airCaloric.baseCv - productCaloric.baseCv) * fresh,
            productCaloric.rise + (airCaloric.rise - productCaloric.rise) * fresh};
}

// Integrate du / d(log V) = -R*T using a linearly implicit trapezoid step.
// The engine's acoustic timestep keeps the volume increment small.
inline double adiabaticEnergy(double energy, CaloricGas gas, double volumeRatio) {
    if (volumeRatio == 1) return energy;
    const double temperature = gas.temperature(energy);
    const double compression = gas.r * std::log(volumeRatio);
    return energy + compression * temperature / (1 - 0.5 * compression / gas.cv(temperature));
}

} // namespace kinetra
