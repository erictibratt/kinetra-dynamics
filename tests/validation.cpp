#include "kinetra/config.hpp"
#include "kinetra/pipe.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

using namespace kinetra;

void check(bool pass, const char* message) {
    if (!pass) throw std::runtime_error(message);
}

void metric(const char* label, double value) {
    std::cout << label << " = " << std::setprecision(9) << value << '\n';
}

void mechanics(const std::filesystem::path& file) {
    const auto cfg = loadConfig(file);
    check(std::abs(cfg.displacement() - 0.0041634) < 1e-7, "V8 displacement");
    const auto g = geometry(cfg);
    check(g[0].firingAngle == 0 && g[4].firingAngle == pi / 2, "firing sequence");
    const auto tdc = slider(cfg, 0), bdc = slider(cfg, pi);
    check(std::abs(bdc.volume / tdc.volume - cfg.compression) < 1e-12, "compression ratio");
    for (double angle = 0; angle < cycle; angle += 0.071) {
        const auto s = slider(cfg, angle);
        const double length = std::hypot(s.pinAlongBank - s.journalAlongBank, s.journalAcrossBank);
        check(std::abs(length - cfg.rod) < 1e-14, "rod length");
        const double numerical = (slider(cfg, angle + 1e-5).volume - slider(cfg, angle - 1e-5).volume) / 2e-5;
        check(std::abs(numerical - s.volumeDerivative) < 1e-12, "pressure torque derivative");
        check(valveLift(cfg.intake, angle) <= cfg.intake.lift, "valve lift limit");
    }
    const auto temporary = std::filesystem::current_path() / "roundtrip-test.json";
    saveConfig(cfg, temporary);
    const auto restored = loadConfig(temporary);
    std::filesystem::remove(temporary);
    check(restored.firingOrder == cfg.firingOrder && restored.displacement() == cfg.displacement(), "configuration round trip");
    const auto four = loadConfig(file.parent_path() / "inline4.json");
    check(four.banks.size() == 4 && geometry(four)[2].firingAngle == pi, "inline-four configuration");
    metric("V8 displacement m3", cfg.displacement());
}

Primitive exactSod(double x) {
    const double xi = (x - 0.5) / 0.2;
    constexpr double p = 0.3031301781, u = 0.9274526200, g = gammaGas;
    const double a = std::sqrt(g), starRho = std::pow(p, 1 / g);
    if (xi < -a) return {1, 0, 1, 1};
    if (xi < u - std::sqrt(g * p / starRho)) {
        const double velocity = 2 * (a + xi) / (g + 1);
        const double ratio = 1 - (g - 1) * velocity / (2 * a);
        return {std::pow(ratio, 2 / (g - 1)), velocity, std::pow(ratio, 2 * g / (g - 1)), 1};
    }
    if (xi < u) return {starRho, u, p, 1};
    if (xi < 1.752155732) return {0.2655737117, u, p, 0};
    return {0.125, 0, 0.1, 0};
}

void sod() {
    constexpr int n = 400;
    Pipe tube(1, n, 1, {1, 0, 1, 1});
    for (int i = n / 2; i < n; ++i) tube.set(i, {0.125, 0, 0.1, 0});
    const auto before = tube.integral();
    tube.advance(0.2);
    const auto after = tube.integral();
    double density{}, pressure{}, velocity{};
    for (int i = 0; i < n; ++i) {
        const auto exact = exactSod((i + 0.5) / n), got = tube.at(i);
        density += std::abs(got.rho - exact.rho) / n;
        pressure += std::abs(got.p - exact.p) / n;
        velocity += std::abs(got.u - exact.u) / n;
    }
    metric("Sod density L1", density);
    metric("Sod pressure L1", pressure);
    metric("Sod velocity L1", velocity);
    metric("Sod relative mass drift", std::abs(after.mass / before.mass - 1));
    metric("Sod relative energy drift", std::abs(after.energy / before.energy - 1));
    check(density < 0.006 && pressure < 0.006 && velocity < 0.015, "Sod exact solution");
    check(std::abs(after.mass - before.mass) < 1e-12 && std::abs(after.energy - before.energy) < 1e-12, "Sod conservation");
    check(tube.rejectedSteps == 0 && tube.firstOrderSteps == 0, "Sod positivity");
}

constexpr Primitive air{atmosphere / (gasR * roomTemperature), 0, atmosphere, 1};

struct Mode { double error, phase, amplitude; };

Mode acousticMode(int n, double cfl, bool closed) {
    Pipe pipe(1, n, 1, air);
    if (!closed) pipe.left.type = pipe.right.type = BoundaryType::periodic;
    const double c = air.soundSpeed();
    const double k = (closed ? 1 : 2) * pi;
    const double duration = (closed ? 2 : 1) / c;
    constexpr double amplitude = 0.5;
    for (int i = 0; i < n; ++i) {
        const double perturbation = amplitude * std::cos(k * (i + 0.5) * pipe.dx());
        pipe.set(i, {air.rho + perturbation / (c * c), closed ? 0 : perturbation / (air.rho * c),
                     air.p + perturbation, 1});
    }
    double clock = 0;
    while (clock < duration) {
        const double dt = std::min(duration - clock, pipe.stableStep(cfl));
        check(pipe.stage(dt), "acoustic stability");
        pipe.commit();
        clock += dt;
    }
    double error{}, cosine{}, sine{};
    for (int i = 0; i < n; ++i) {
        const double x = k * (i + 0.5) * pipe.dx();
        const double value = (pipe.at(i).p - air.p) / amplitude;
        error += std::pow(value - std::cos(x), 2) / n;
        cosine += 2 * value * std::cos(x) / n;
        sine += 2 * value * std::sin(x) / n;
    }
    return {std::sqrt(error), std::atan2(sine, cosine), std::hypot(cosine, sine)};
}

double reflected(BoundaryType type) {
    Pipe pipe(1, 240, 1, air);
    pipe.right.type = type;
    const double c = air.soundSpeed();
    for (int i = 0; i < pipe.size(); ++i) {
        const double x = (i + 0.5) * pipe.dx();
        const double p = 30 * std::exp(-std::pow((x - 0.55) / 0.07, 2));
        pipe.set(i, {air.rho + p / (c * c), p / (air.rho * c), air.p + p, 1});
    }
    pipe.advance(0.85 / c);
    return (pipe.at(144).p - air.p) / 30;
}

void acoustics() {
    const auto coarse = acousticMode(64, 0.44, false);
    const auto fine = acousticMode(128, 0.44, false);
    const auto lowDt = acousticMode(128, 0.055, false);
    const auto closed = acousticMode(128, 0.44, true);
    metric("acoustic normalized RMS 64 cells", coarse.error);
    metric("acoustic normalized RMS 128 cells", fine.error);
    metric("acoustic observed spatial convergence order", std::log2(coarse.error / fine.error));
    metric("acoustic phase error rad per period", fine.phase);
    metric("acoustic amplitude retained", fine.amplitude);
    metric("timestep sweep phase delta rad", std::abs(fine.phase - lowDt.phase));
    metric("closed-closed fundamental period return RMS", closed.error);
    check(fine.error < 0.008 && coarse.error / fine.error > 2.5, "smooth acoustic convergence");
    check(std::abs(fine.phase - lowDt.phase) < 0.003 && fine.amplitude > 0.995, "acoustic dispersion or dissipation");
    check(closed.error < 0.006, "closed pipe resonance");
    const double wall = reflected(BoundaryType::wall);
    const double release = reflected(BoundaryType::pressureRelease);
    const double matched = reflected(BoundaryType::anechoic);
    metric("wall reflected pulse fraction", wall);
    metric("pressure-release reflected pulse fraction", release);
    metric("anechoic reflected pulse fraction", matched);
    check(wall > 0.92 && release < -0.92 && std::abs(matched) < 0.01, "pulse reflection / radiation boundary");
}

void geometryFlow() {
    const double forward = orifice(air, {air.rho * 0.4, 0, air.p * 0.4, 1}, 0.001);
    const double harder = orifice(air, {air.rho * 0.2, 0, air.p * 0.2, 1}, 0.001);
    const double analytical = 0.001 * air.p * std::sqrt(gammaGas / (gasR * roomTemperature))
                            * std::pow(2 / (gammaGas + 1), (gammaGas + 1) / (2 * (gammaGas - 1)));
    metric("choked flow kg/s", forward);
    check(std::abs(forward - analytical) < 1e-12 && forward == harder, "choked flow");

    constexpr int n = 100;
    Pipe pipe(1, n, 1, air);
    std::vector<double> area(n + 1);
    for (int i = 0; i <= n; ++i) area[i] = 1 + 0.35 * std::cos(2 * pi * i / n);
    pipe.setGeometry(area);
    pipe.advance(0.002);
    double maximum{};
    for (int i = 0; i < n; ++i) maximum = std::max(maximum, std::abs(pipe.at(i).u));
    metric("varying area equilibrium max velocity m/s", maximum);
    check(maximum < 1e-11, "varying area equilibrium");

    auto isentropic = [](double a) {
        const auto relation = [](double mach) {
            return std::pow((2.0 / (gammaGas + 1)) * (1 + 0.2 * mach * mach), 3) / mach;
        };
        double lo = 0.001, hi = 1.0;
        for (int i = 0; i < 50; ++i) {
            const double mid = (lo + hi) / 2;
            if (relation(mid) > a / 0.33) lo = mid;
            else hi = mid;
        }
        const double mach = (lo + hi) / 2;
        const double ratio = 1 / (1 + 0.2 * mach * mach);
        const double temperature = roomTemperature * ratio;
        const double pressure = atmosphere * std::pow(ratio, 3.5);
        return Primitive{pressure / (gasR * temperature), mach * std::sqrt(gammaGas * gasR * temperature), pressure, 1};
    };
    for (int i = 0; i < n; ++i) pipe.set(i, isentropic((area[i] + area[i + 1]) / 2));
    pipe.left = {BoundaryType::ambient, isentropic(area.front())};
    pipe.right = {BoundaryType::ambient, isentropic(area.back())};
    const double reference = forward * 330;
    pipe.advance(0.006);
    double error{};
    for (int i = 3; i < n - 3; ++i) {
        const auto w = pipe.at(i);
        error = std::max(error, std::abs(w.rho * w.u * (area[i] + area[i + 1]) / (2 * reference) - 1));
    }
    metric("isentropic nozzle max mass-flow relative error", error);
    check(error < 0.018, "isentropic variable-area nozzle");
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::runtime_error("expected path to V8 configuration");
        mechanics(argv[1]);
        sod();
        acoustics();
        geometryFlow();
        std::cout << "Validation passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Validation failed: " << error.what() << '\n';
        return 1;
    }
}
