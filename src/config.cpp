#include "kinetra/config.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace kinetra {
namespace {

struct Field { std::string_view key; double EngineConfig::*member; };
constexpr std::array fields{
    Field{"bore_m", &EngineConfig::bore},
    Field{"stroke_m", &EngineConfig::stroke},
    Field{"rod_m", &EngineConfig::rod},
    Field{"compression_ratio", &EngineConfig::compression},
    Field{"bank_angle_deg", &EngineConfig::bankAngle},
    Field{"intake_discharge", &EngineConfig::intakeDischarge},
    Field{"exhaust_discharge", &EngineConfig::exhaustDischarge},
    Field{"intake_cam_retard_deg", &EngineConfig::intakeCamRetard},
    Field{"exhaust_cam_retard_deg", &EngineConfig::exhaustCamRetard},
    Field{"cam_ramp_start_rpm", &EngineConfig::camRampStartRpm},
    Field{"cam_ramp_end_rpm", &EngineConfig::camRampEndRpm},
    Field{"cam_min_pedal", &EngineConfig::camMinPedal},
    Field{"cam_response_s", &EngineConfig::camResponse},
    Field{"cylinder_spacing_m", &EngineConfig::cylinderSpacing},
    Field{"crank_inertia_kg_m2", &EngineConfig::inertia},
    Field{"flywheel_inertia_kg_m2", &EngineConfig::flywheel},
    Field{"friction_nm", &EngineConfig::baseFriction},
    Field{"viscous_friction_nm_s", &EngineConfig::viscousFriction},
    Field{"idle_rpm", &EngineConfig::idleRpm},
    Field{"limit_rpm", &EngineConfig::limitRpm},
    Field{"starter_nm", &EngineConfig::starterTorque},
    Field{"starter_free_rpm", &EngineConfig::starterRpm},
    Field{"ignition_advance_deg", &EngineConfig::ignitionAdvance},
    Field{"burn_duration_deg", &EngineConfig::burnDegrees},
    Field{"combustion_efficiency", &EngineConfig::efficiency},
    Field{"air_fuel_ratio", &EngineConfig::airFuelRatio},
    Field{"wall_temperature_k", &EngineConfig::wallTemperature},
    Field{"wall_heat_transfer_w_m2k", &EngineConfig::heatTransfer},
    Field{"gas_model", &EngineConfig::gasModel},
    Field{"cell_size_m", &EngineConfig::dx},
    Field{"intake_runner_m", &EngineConfig::intakeRunner},
    Field{"intake_diameter_m", &EngineConfig::intakeDiameter},
    Field{"exhaust_runner_m", &EngineConfig::exhaustRunner},
    Field{"exhaust_diameter_m", &EngineConfig::exhaustDiameter},
    Field{"plenum_m3", &EngineConfig::plenumVolume},
    Field{"collector_m3", &EngineConfig::collectorVolume},
    Field{"throttle_diameter_m", &EngineConfig::throttleDiameter},
    Field{"intake_layout", &EngineConfig::intakeLayout},
    Field{"intake_flap_loss_coefficient", &EngineConfig::intakeFlapLoss},
    Field{"intake_flap_open_rpm", &EngineConfig::intakeFlapOpenRpm},
    Field{"intake_flap_open_pedal", &EngineConfig::intakeFlapOpenPedal},
    Field{"intake_flap_response_s", &EngineConfig::intakeFlapResponse},
    Field{"tail_length_m", &EngineConfig::tailLength},
    Field{"tail_diameter_m", &EngineConfig::tailDiameter},
    Field{"airbox_length_m", &EngineConfig::airboxLength},
    Field{"airbox_diameter_m", &EngineConfig::airboxDiameter},
    Field{"muffler_length_m", &EngineConfig::mufflerLength},
    Field{"muffler_diameter_m", &EngineConfig::mufflerDiameter},
    Field{"exhaust_darcy_factor", &EngineConfig::exhaustFriction},
    Field{"catalyst_loss_coefficient", &EngineConfig::catalyticLoss},
    Field{"resonator_length_m", &EngineConfig::resonatorLength},
    Field{"resonator_neck_diameter_m", &EngineConfig::resonatorDiameter},
    Field{"air_filter_loss_coefficient", &EngineConfig::airFilterLoss},
    Field{"exhaust_heat_transfer_w_m2k", &EngineConfig::exhaustHeatTransfer},
    Field{"exhaust_crossover", &EngineConfig::crossover},
    Field{"crossover_length_m", &EngineConfig::crossoverLength},
    Field{"crossover_diameter_m", &EngineConfig::crossoverDiameter},
};

struct JsonValue {
    bool array{};
    std::vector<double> numbers;
};

// The configuration schema consists of a numeric JSON object and numeric arrays.
class Reader {
public:
    explicit Reader(std::string text) : text_(std::move(text)) {}

    std::map<std::string, JsonValue, std::less<>> read() {
        std::map<std::string, JsonValue, std::less<>> result;
        require('{');
        if (!take('}')) {
            do {
                require('"');
                const auto start = position_;
                while (position_ < text_.size() && text_[position_] != '"') {
                    const char c = text_[position_++];
                    if (!(c == '_' || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
                        fail("invalid configuration key");
                }
                if (position_ == text_.size()) fail("unterminated key");
                auto key = text_.substr(start, position_ - start);
                ++position_;
                require(':');
                JsonValue value;
                value.array = take('[');
                if (value.array) {
                    if (!take(']')) {
                        do { value.numbers.push_back(number()); } while (take(','));
                        require(']');
                    }
                } else {
                    value.numbers.push_back(number());
                }
                if (!result.emplace(key, std::move(value)).second) fail("duplicate key " + key);
            } while (take(','));
            require('}');
        }
        skip();
        if (position_ != text_.size()) fail("unexpected content");
        return result;
    }

private:
    void skip() { while (position_ < text_.size() && std::string_view(" \r\n\t").find(text_[position_]) != std::string_view::npos) ++position_; }
    bool take(char c) {
        skip();
        if (position_ == text_.size() || text_[position_] != c) return false;
        ++position_;
        return true;
    }
    [[noreturn]] void fail(const std::string& msg) const {
        throw std::runtime_error(msg + " at byte " + std::to_string(position_));
    }
    void require(char c) { if (!take(c)) fail(std::string("expected ") + c); }
    double number() {
        skip();
        const auto start = position_;
        auto digit = [this] { return position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9'; };
        auto digits = [&] {
            if (!digit()) fail("expected digit");
            while (digit()) ++position_;
        };
        if (position_ < text_.size() && text_[position_] == '-') ++position_;
        if (position_ < text_.size() && text_[position_] == '0') ++position_;
        else digits();
        if (position_ < text_.size() && text_[position_] == '.') { ++position_; digits(); }
        if (position_ < text_.size() && (text_[position_] == 'e' || text_[position_] == 'E')) {
            ++position_;
            if (position_ < text_.size() && (text_[position_] == '-' || text_[position_] == '+')) ++position_;
            digits();
        }
        double result{};
        const auto end = text_.data() + position_;
        const auto parsed = std::from_chars(text_.data() + start, end, result);
        if (parsed.ec != std::errc{} || parsed.ptr != end || !std::isfinite(result)) fail("invalid numeric value");
        return result;
    }

    std::string text_;
    std::size_t position_{};
};

void range(double value, double minimum, double maximum, std::string_view name) {
    if (!(value >= minimum && value <= maximum))
        throw std::invalid_argument(std::string(name) + " is outside its supported range");
}

void valveRanges(const ValveTiming& valve, double bore) {
    range(valve.open, -180, 719, "valve opening");
    range(valve.close - valve.open, 20, 390, "valve duration");
    range(valve.lift, 0.0001, valve.diameter * 0.5, "valve lift");
    range(valve.diameter, 0.005, bore * 0.46, "valve diameter");
    range(valve.nose, 0, 1, "valve nose profile");
}

} // namespace

void EngineConfig::validate() const {
    const auto count = firingOrder.size();
    if (count < 1 || count > 16 || banks.size() != count || crankPhase.size() != count)
        throw std::invalid_argument("firing order, banks and crank phase require one entry per cylinder (1 to 16)");
    std::vector<bool> used(count, false);
    for (auto number : firingOrder) {
        if (number < 1 || static_cast<std::size_t>(number) > count || used[number - 1])
            throw std::invalid_argument("firing order must be a permutation of cylinder numbers");
        used[number - 1] = true;
    }
    for (int bank : banks) range(bank, 0, 1, "bank");
    for (auto phase : crankPhase) {
        if (phase != -1) range(phase, 0, 359.999999, "crank phase");
    }
    const auto cylinders = geometry(*this);
    double previous = cylinders[static_cast<std::size_t>(firingOrder.back() - 1)].firingAngle - cycle;
    for (const int cylinder : firingOrder) {
        const double current = cylinders[static_cast<std::size_t>(cylinder - 1)].firingAngle;
        if (current <= previous) throw std::invalid_argument("crank phases must follow the configured firing order");
        previous = current;
    }
    range(bore, 0.035, 0.20, "bore");
    range(stroke, 0.025, 0.20, "stroke");
    range(rod, 0.60 * stroke, 0.60, "rod length");
    range(compression, 4, 24, "compression ratio");
    range(bankAngle, 0, 180, "bank angle");
    range(cylinderSpacing, bore, 0.6, "cylinder spacing");
    valveRanges(intake, bore);
    valveRanges(exhaust, bore);
    range(intakeDischarge,0.10,1.0,"intake valve discharge coefficient");
    range(exhaustDischarge,0.10,1.0,"exhaust valve discharge coefficient");
    range(intakeCamRetard,-42,42,"intake cam retard (crank degrees)");
    range(exhaustCamRetard,-42,42,"exhaust cam retard (crank degrees)");
    range(camRampStartRpm,0,15900,"cam phasing start speed");
    range(camRampEndRpm,camRampStartRpm+100,16000,"cam phasing full speed");
    range(camMinPedal,0,0.95,"cam phasing minimum pedal");
    range(camResponse,0.005,2,"cam phaser response (seconds)");
    range(inertia, 0.015, 10, "crank inertia");
    range(flywheel, 0, 10, "flywheel inertia");
    range(baseFriction, 0, 500, "friction");
    range(viscousFriction, 0, 1, "viscous friction");
    range(idleRpm, 400, 2500, "idle RPM");
    range(limitRpm, idleRpm + 100, 16000, "limit RPM");
    range(starterTorque, 1, 1500, "starter torque");
    range(starterRpm, 100, idleRpm, "starter free RPM");
    range(ignitionAdvance, -15, 55, "ignition advance");
    range(burnDegrees, 10, 125, "burn duration");
    range(efficiency, 0, 1, "combustion efficiency");
    range(airFuelRatio, 8, 24, "air-fuel ratio");
    range(wallTemperature, 250, 950, "wall temperature");
    range(heatTransfer, 0, 3000, "wall heat transfer");
    if (gasModel != 0 && gasModel != 1)
        throw std::invalid_argument("gas model must be 0 (constant properties) or 1 (thermally perfect)");
    range(dx, 0.001, 0.020, "cell size");
    for (double d : {intakeDiameter, exhaustDiameter, throttleDiameter, tailDiameter, airboxDiameter, mufflerDiameter, resonatorDiameter})
        range(d, 0.008, 0.30, "pipe or throttle diameter");
    for (double length : {intakeRunner, exhaustRunner, tailLength, airboxLength, resonatorLength})
        range(length, 4 * dx, 8, "pipe length");
    range(mufflerLength, 0, tailLength * 0.8, "muffler length");
    range(exhaustFriction, 0, 0.3, "Darcy friction factor");
    range(exhaustHeatTransfer, 0, 1000, "exhaust heat transfer");
    range(catalyticLoss, 0, 15, "catalyst loss");
    range(airFilterLoss, 0, 15, "air filter loss");
    range(plenumVolume, 0.0002, 0.1, "plenum volume");
    range(collectorVolume, 0.0001, 0.1, "collector volume");
    const bool twoBanks = std::find(banks.begin(),banks.end(),0)!=banks.end()
                       && std::find(banks.begin(),banks.end(),1)!=banks.end();
    if (intakeLayout!=0 && intakeLayout!=1 && intakeLayout!=2)
        throw std::invalid_argument("intake layout must be 0 (single), 1 (dual shared), or 2 (dual split)");
    if (intakePlenums()==2 && !twoBanks)
        throw std::invalid_argument("split intake plenums require both cylinder banks");
    range(intakeFlapLoss, 0, 20, "intake flap loss coefficient");
    range(intakeFlapOpenRpm, 600, 16000, "intake flap fully open speed");
    range(intakeFlapOpenPedal, 0.1, 1, "intake flap fully open pedal");
    range(intakeFlapResponse, 0.005, 2, "intake flap response");
    if(crossover!=0&&crossover!=1&&crossover!=2)
        throw std::invalid_argument("exhaust crossover must be 0 (dual), 1 (H), or 2 (X)");
    if(crossover!=0 && !twoBanks)
        throw std::invalid_argument("an exhaust crossover requires both cylinder banks");
    range(crossoverLength, 4*dx, 3, "crossover length");
    range(crossoverDiameter, 0.008, 0.15, "crossover diameter");
    if (sportWotUpshiftRpm != 0 || sportShiftRiseRpmPerSecond != 0) {
        if (!(sportWotUpshiftRpm > idleRpm && sportWotUpshiftRpm <= limitRpm))
            throw std::invalid_argument("sport WOT upshift RPM must lie above idle and no higher than the limiter");
        if (!(sportShiftRiseRpmPerSecond > 0 && sportShiftRiseRpmPerSecond <= 100000))
            throw std::invalid_argument("sport shift rise rate must be positive and finite");
    }
}

EngineConfig loadConfig(const std::filesystem::path& file) {
    std::ifstream input(file, std::ios::binary);
    if (!input) throw std::runtime_error("cannot read engine configuration");
    std::ostringstream data;
    data << input.rdbuf();
    return parseConfig(data.str());
}

EngineConfig parseConfig(std::string document) {
    auto values = Reader(std::move(document)).read();
    EngineConfig cfg;
    for (const auto& [key, member] : fields) {
        if (auto it = values.find(key); it != values.end()) {
            if (it->second.array) throw std::runtime_error(std::string(key) + " requires a number");
            cfg.*member = it->second.numbers.front();
            values.erase(it);
        }
    }
    auto vector = [&values](const char* name, auto& entries) {
        const auto it = values.find(name);
        if (it == values.end()) return;
        if (!it->second.array) throw std::runtime_error(std::string(name) + " requires an array");
        using Element = typename std::remove_reference_t<decltype(entries)>::value_type;
        entries.clear();
        for (const auto value : it->second.numbers) {
            if constexpr (std::is_same_v<Element, int>) {
                if (std::trunc(value) != value || std::abs(value) > 32767)
                    throw std::runtime_error(std::string(name) + " requires integer entries");
            }
            entries.push_back(static_cast<Element>(value));
        }
        values.erase(it);
    };
    auto timing = [&vector](const char* name, ValveTiming& valve) {
        std::vector<double> entries{valve.open, valve.close, valve.lift, valve.diameter, valve.nose};
        vector(name, entries);
        if (entries.size() < 4 || entries.size() > 5)
            throw std::runtime_error(std::string(name) + " requires four numbers plus an optional nose-profile parameter");
        valve = {entries[0], entries[1], entries[2], entries[3], entries.size()==5?entries[4]:0};
    };
    vector("firing_order", cfg.firingOrder);
    vector("banks", cfg.banks);
    if (!values.contains("crank_phase_deg")) cfg.crankPhase.assign(cfg.banks.size(), -1);
    vector("crank_phase_deg", cfg.crankPhase);
    timing("intake_valve", cfg.intake);
    timing("exhaust_valve", cfg.exhaust);
    auto scalar = [&values](const char* name, double& target) {
        const auto it = values.find(name);
        if (it == values.end()) return;
        if (it->second.array) throw std::runtime_error(std::string(name) + " requires a number");
        target = it->second.numbers.front();
        values.erase(it);
    };
    scalar("sport_wot_upshift_rpm", cfg.sportWotUpshiftRpm);
    scalar("sport_shift_rise_rpm_per_s", cfg.sportShiftRiseRpmPerSecond);
    if (!values.empty()) throw std::runtime_error("unrecognized configuration key " + values.begin()->first);
    cfg.validate();
    return cfg;
}

namespace {
std::string configJsonImpl(const EngineConfig& cfg, bool includeShiftCalibration) {
    cfg.validate();
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << std::setprecision(17) << "{\n";
    for (const auto& [key, member] : fields)
        output << "  \"" << key << "\": " << cfg.*member << ",\n";
    auto array = [&output](const char* name, const auto& entries, const char* end) {
        output << "  \"" << name << "\": [";
        const char* separator = "";
        for (const auto value : entries) { output << separator << value; separator = ", "; }
        output << "]" << end << "\n";
    };
    const bool shiftFields = includeShiftCalibration
        && (cfg.sportWotUpshiftRpm != 0 || cfg.sportShiftRiseRpmPerSecond != 0);
    array("firing_order", cfg.firingOrder, ",");
    array("banks", cfg.banks, ",");
    array("crank_phase_deg", cfg.crankPhase, ",");
    array("intake_valve", std::array{cfg.intake.open,cfg.intake.close,cfg.intake.lift,cfg.intake.diameter,cfg.intake.nose}, ",");
    array("exhaust_valve", std::array{cfg.exhaust.open,cfg.exhaust.close,cfg.exhaust.lift,cfg.exhaust.diameter,cfg.exhaust.nose}, shiftFields ? "," : "");
    if (shiftFields) {
        output << "  \"sport_wot_upshift_rpm\": " << cfg.sportWotUpshiftRpm;
        if (cfg.sportShiftRiseRpmPerSecond != 0)
            output << ",\n  \"sport_shift_rise_rpm_per_s\": " << cfg.sportShiftRiseRpmPerSecond;
        output << "\n";
    }
    output << "}\n";
    return output.str();
}
} // namespace

std::string configJson(const EngineConfig& cfg) {
    return configJsonImpl(cfg, true);
}

std::string configPhysicsJson(const EngineConfig& cfg) {
    return configJsonImpl(cfg, false);
}

void saveConfig(const EngineConfig& cfg, const std::filesystem::path& file) {
    const auto json=configJson(cfg);
    std::ofstream output(file,std::ios::binary);
    if(!output) throw std::runtime_error("cannot write engine configuration");
    output<<json;
    output.close();
    if (!output) throw std::runtime_error("configuration write failed");
}

std::filesystem::path defaultConfigPath(const std::filesystem::path& executable) {
    const auto adjacent=executable.parent_path()/"configs"/"v8.json";
    if(std::filesystem::is_regular_file(adjacent)) return adjacent;
    const auto working=std::filesystem::path("configs")/"v8.json";
    if(std::filesystem::is_regular_file(working)) return working;
    throw std::runtime_error("reference V8 configuration is missing; pass --config or restore configs/v8.json");
}

std::filesystem::path engineConfigPath(const std::filesystem::path& executable, std::string_view engine) {
    const auto known = std::any_of(enginePresets.begin(), enginePresets.end(),
                                   [&](const EnginePresetInfo& preset) { return preset.id == engine; });
    if (!known)
        throw std::invalid_argument("unknown engine preset; expected v8, v8-single-intake, inline4, inline6 or boxer6");
    const auto name = std::string(engine) + ".json";
    const auto adjacent = executable.parent_path() / "configs" / name;
    if (std::filesystem::is_regular_file(adjacent)) return adjacent;
    const auto working = std::filesystem::path("configs") / name;
    if (std::filesystem::is_regular_file(working)) return working;
    throw std::runtime_error("engine preset " + std::string(engine) + " is missing; pass --config or restore configs/" + name);
}

} // namespace kinetra
