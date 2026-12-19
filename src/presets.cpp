#include "kinetra/presets.hpp"
#include "kinetra/drive_session.hpp"

#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>
#include <variant>
#include <vector>

namespace kinetra {
namespace {

struct Json {
    using Array = std::vector<Json>;
    using Object = std::map<std::string, Json, std::less<>>;
    std::variant<std::nullptr_t, bool, double, std::string, Array, Object> value{nullptr};

    [[nodiscard]] const Object& object(const std::string& context) const {
        const auto* result = std::get_if<Object>(&value);
        if (!result) throw std::invalid_argument(context + " must be a JSON object");
        return *result;
    }
    [[nodiscard]] const Array& array(const std::string& context) const {
        const auto* result = std::get_if<Array>(&value);
        if (!result) throw std::invalid_argument(context + " must be a JSON array");
        return *result;
    }
    [[nodiscard]] double number(const std::string& context) const {
        const auto* result = std::get_if<double>(&value);
        if (!result) throw std::invalid_argument(context + " must be a number");
        return *result;
    }
    [[nodiscard]] std::string_view string(const std::string& context) const {
        const auto* result = std::get_if<std::string>(&value);
        if (!result) throw std::invalid_argument(context + " must be a string");
        return *result;
    }
};

class Parser {
public:
    explicit Parser(std::string_view document) : text_(document) {}

    Json parse() {
        Json result = value();
        skip();
        if (position_ != text_.size()) fail("unexpected trailing content");
        return result;
    }

private:
    [[noreturn]] void fail(const std::string& message) const {
        throw std::invalid_argument("invalid drive preset JSON: " + message + " at byte " +
                                    std::to_string(position_));
    }
    void skip() {
        while (position_ < text_.size() &&
               (text_[position_] == ' ' || text_[position_] == '\t' || text_[position_] == '\r' ||
                text_[position_] == '\n'))
            ++position_;
    }
    bool take(char c) {
        skip();
        if (position_ == text_.size() || text_[position_] != c) return false;
        ++position_;
        return true;
    }
    void require(char c) {
        if (!take(c)) fail(std::string("expected '") + c + "'");
    }
    Json value() {
        skip();
        if (position_ >= text_.size()) fail("unexpected end of document");
        const char c = text_[position_];
        if (c == '{') return object();
        if (c == '[') return array();
        if (c == '"') { Json j; j.value = string(); return j; }
        if (c == 't') { literal("true"); Json j; j.value = true; return j; }
        if (c == 'f') { literal("false"); Json j; j.value = false; return j; }
        if (c == 'n') { literal("null"); return Json{}; }
        if (c == '-' || (c >= '0' && c <= '9')) { Json j; j.value = number(); return j; }
        fail("unexpected character");
    }
    void literal(std::string_view token) {
        if (text_.substr(position_, token.size()) != token) fail("invalid literal");
        position_ += token.size();
    }
    Json object() {
        require('{');
        Json result;
        Json::Object entries;
        if (take('}')) { result.value = std::move(entries); return result; }
        for (;;) {
            skip();
            if (position_ >= text_.size() || text_[position_] != '"') fail("expected object key");
            std::string key = string();
            require(':');
            if (!entries.emplace(std::move(key), value()).second) fail("duplicate object key");
            if (take('}')) break;
            require(',');
        }
        result.value = std::move(entries);
        return result;
    }
    Json array() {
        require('[');
        Json result;
        Json::Array entries;
        if (take(']')) { result.value = std::move(entries); return result; }
        for (;;) {
            entries.push_back(value());
            if (take(']')) break;
            require(',');
        }
        result.value = std::move(entries);
        return result;
    }
    std::string string() {
        require('"');
        std::string result;
        while (position_ < text_.size()) {
            const unsigned char c = static_cast<unsigned char>(text_[position_++]);
            if (c == '"') return result;
            if (c < 0x20) fail("control character in string");
            if (c != '\\') { result.push_back(static_cast<char>(c)); continue; }
            if (position_ >= text_.size()) fail("unterminated escape");
            const char escaped = text_[position_++];
            switch (escaped) {
            case '"': result.push_back('"'); break;
            case '\\': result.push_back('\\'); break;
            case '/': result.push_back('/'); break;
            case 'b': result.push_back('\b'); break;
            case 'f': result.push_back('\f'); break;
            case 'n': result.push_back('\n'); break;
            case 'r': result.push_back('\r'); break;
            case 't': result.push_back('\t'); break;
            default: fail("unsupported string escape");
            }
        }
        fail("unterminated string");
    }
    double number() {
        const auto start = position_;
        auto digit = [&] { return position_ < text_.size() && text_[position_] >= '0' && text_[position_] <= '9'; };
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
        if (parsed.ec != std::errc{} || parsed.ptr != end || !std::isfinite(result))
            fail("invalid number");
        return result;
    }

    std::string_view text_;
    std::size_t position_{};
};

void rejectUnknown(const Json::Object& object, std::initializer_list<std::string_view> allowed,
                   std::string_view section) {
    for (const auto& [key, value] : object) {
        bool known = false;
        for (const auto name : allowed)
            if (key == name) { known = true; break; }
        if (!known)
            throw std::invalid_argument("unknown drive preset key '" + std::string(section) + "." + key + "'");
    }
}

void setNumber(const Json::Object& object, std::string_view section, std::string_view key, double& target) {
    if (const auto it = object.find(key); it != object.end())
        target = it->second.number(std::string(section) + "." + std::string(key));
}

void setBool(const Json::Object& object, std::string_view section, std::string_view key, bool& target) {
    if (const auto it = object.find(key); it != object.end()) {
        const auto* value = std::get_if<bool>(&it->second.value);
        if (!value) throw std::invalid_argument(std::string(section) + "." + std::string(key) + " must be a boolean");
        target = *value;
    }
}

std::string formatNumber(double value) {
    if (!std::isfinite(value)) throw std::invalid_argument("drive preset values must be finite");
    char buffer[64]{};
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    if (result.ec != std::errc{}) throw std::runtime_error("could not format preset number");
    return std::string(buffer, result.ptr);
}

void writeNumber(std::ostream& out, std::string_view key, double value, bool comma = true) {
    out << "    \"" << key << "\": " << formatNumber(value) << (comma ? ",\n" : "\n");
}

void parseVehicle(const Json::Object& o, VehicleConfig& c) {
    rejectUnknown(o, {"mass_kg", "yaw_inertia_kg_m2", "roll_inertia_kg_m2", "pitch_inertia_kg_m2",
                      "cg_to_front_m", "cg_to_rear_m", "track_width_m", "cg_height_m", "max_steer_angle_rad",
                      "wheel_inertia_kg_m2", "max_brake_torque_nm", "brake_bias_front",
                      "handbrake_torque_nm", "drag_area_m2", "downforce_area_m2",
                      "downforce_front_share", "roll_stiffness_front", "air_density_kg_m3"}, "vehicle");
    setNumber(o, "vehicle", "mass_kg", c.mass);
    setNumber(o, "vehicle", "yaw_inertia_kg_m2", c.yawInertia);
    setNumber(o, "vehicle", "roll_inertia_kg_m2", c.rollInertia);
    setNumber(o, "vehicle", "pitch_inertia_kg_m2", c.pitchInertia);
    setNumber(o, "vehicle", "cg_to_front_m", c.cgToFront);
    setNumber(o, "vehicle", "cg_to_rear_m", c.cgToRear);
    setNumber(o, "vehicle", "track_width_m", c.trackWidth);
    setNumber(o, "vehicle", "cg_height_m", c.cgHeight);
    setNumber(o, "vehicle", "max_steer_angle_rad", c.maxSteerAngle);
    setNumber(o, "vehicle", "wheel_inertia_kg_m2", c.wheelInertia);
    setNumber(o, "vehicle", "max_brake_torque_nm", c.maxBrakeTorque);
    setNumber(o, "vehicle", "brake_bias_front", c.brakeBiasFront);
    setNumber(o, "vehicle", "handbrake_torque_nm", c.handbrakeTorque);
    setNumber(o, "vehicle", "drag_area_m2", c.dragArea);
    setNumber(o, "vehicle", "downforce_area_m2", c.downforceArea);
    setNumber(o, "vehicle", "downforce_front_share", c.downforceFrontShare);
    setNumber(o, "vehicle", "roll_stiffness_front", c.rollStiffnessFront);
    setNumber(o, "vehicle", "air_density_kg_m3", c.airDensity);
}

void parseTire(const Json::Object& o, TireConfig& c) {
    rejectUnknown(o, {"radius_m", "peak_friction", "peak_slip_ratio", "peak_slip_angle_rad",
                      "shape_b", "shape_c", "shape_e", "load_reference_n", "load_sensitivity",
                      "relaxation_length_m", "low_speed_m_s", "rolling_resistance",
                      "camber_stiffness", "camber_grip_loss"}, "tire");
    setNumber(o, "tire", "radius_m", c.radius);
    setNumber(o, "tire", "peak_friction", c.peakFriction);
    setNumber(o, "tire", "peak_slip_ratio", c.peakSlipRatio);
    setNumber(o, "tire", "peak_slip_angle_rad", c.peakSlipAngle);
    setNumber(o, "tire", "shape_b", c.shapeB);
    setNumber(o, "tire", "shape_c", c.shapeC);
    setNumber(o, "tire", "shape_e", c.shapeE);
    setNumber(o, "tire", "load_reference_n", c.loadReference);
    setNumber(o, "tire", "load_sensitivity", c.loadSensitivity);
    setNumber(o, "tire", "relaxation_length_m", c.relaxationLength);
    setNumber(o, "tire", "low_speed_m_s", c.lowSpeed);
    setNumber(o, "tire", "rolling_resistance", c.rollingResistance);
    setNumber(o, "tire", "camber_stiffness", c.camberStiffness);
    setNumber(o, "tire", "camber_grip_loss", c.camberGripLoss);
}

void parseSuspension(const Json::Object& o, VehicleConfig& c) {
    rejectUnknown(o, {"unsprung_mass_kg", "spring_rate_front_n_m", "spring_rate_rear_n_m",
                      "damper_front_n_s_m", "damper_rear_n_s_m", "damper_compression_fraction",
                      "damper_blowoff_velocity_m_s", "damper_blowoff_factor",
                      "anti_roll_front_n_m", "anti_roll_rear_n_m",
                      "tire_vertical_stiffness_n_m", "tire_vertical_damping_n_s_m",
                      "max_compression_m", "max_rebound_m", "bump_stop_rate_n_m", "rebound_stop_rate_n_m",
                      "bump_stop_damping_n_s_m", "rebound_stop_damping_n_s_m",
                      "camber_gain_rad_m", "bump_steer_gain_rad_m"}, "suspension");
    setNumber(o, "suspension", "unsprung_mass_kg", c.unsprungMass);
    setNumber(o, "suspension", "spring_rate_front_n_m", c.suspensionStiffnessFront);
    setNumber(o, "suspension", "spring_rate_rear_n_m", c.suspensionStiffnessRear);
    setNumber(o, "suspension", "damper_front_n_s_m", c.suspensionDampingFront);
    setNumber(o, "suspension", "damper_rear_n_s_m", c.suspensionDampingRear);
    setNumber(o, "suspension", "damper_compression_fraction", c.damperCompressionFraction);
    setNumber(o, "suspension", "damper_blowoff_velocity_m_s", c.damperBlowoffVelocity);
    setNumber(o, "suspension", "damper_blowoff_factor", c.damperBlowoffFactor);
    setNumber(o, "suspension", "anti_roll_front_n_m", c.antiRollStiffnessFront);
    setNumber(o, "suspension", "anti_roll_rear_n_m", c.antiRollStiffnessRear);
    setNumber(o, "suspension", "tire_vertical_stiffness_n_m", c.tireVerticalStiffness);
    setNumber(o, "suspension", "tire_vertical_damping_n_s_m", c.tireVerticalDamping);
    setNumber(o, "suspension", "max_compression_m", c.maxSuspensionCompression);
    setNumber(o, "suspension", "max_rebound_m", c.maxSuspensionRebound);
    setNumber(o, "suspension", "bump_stop_rate_n_m", c.bumpStopStiffness);
    setNumber(o, "suspension", "rebound_stop_rate_n_m", c.reboundStopStiffness);
    setNumber(o, "suspension", "bump_stop_damping_n_s_m", c.bumpStopDamping);
    setNumber(o, "suspension", "rebound_stop_damping_n_s_m", c.reboundStopDamping);
    setNumber(o, "suspension", "camber_gain_rad_m", c.suspensionCamberGain);
    setNumber(o, "suspension", "bump_steer_gain_rad_m", c.bumpSteerGain);
}

void parseDriveline(const Json::Object& o, DrivelineConfig& c) {
    rejectUnknown(o, {"layout", "gear_ratios", "reverse_ratio", "final_drive", "efficiency",
                      "max_clutch_torque_nm", "gearbox_inertia_kg_m2", "max_brake_torque_nm",
                      "front_torque_share", "rear_lsd_stiffness_nm_s_rad", "rear_lsd_torque_capacity_nm",
                      "front_lsd_stiffness_nm_s_rad", "front_lsd_torque_capacity_nm",
                      "centre_lsd_stiffness_nm_s_rad", "centre_lsd_torque_capacity_nm"}, "driveline");
    if (const auto it = o.find("layout"); it != o.end()) {
        const auto name = it->second.string("driveline.layout");
        if (!parseDriveLayout(name, c.layout))
            throw std::invalid_argument("driveline.layout must be awd, rwd or fwd");
    }
    if (const auto it = o.find("gear_ratios"); it != o.end()) {
        const auto& values = it->second.array("driveline.gear_ratios");
        if (values.size() != c.gearRatios.size())
            throw std::invalid_argument("driveline.gear_ratios must contain exactly six ratios");
        for (std::size_t i = 0; i < values.size(); ++i)
            c.gearRatios[i] = values[i].number("driveline.gear_ratios");
    }
    setNumber(o, "driveline", "reverse_ratio", c.reverseRatio);
    setNumber(o, "driveline", "final_drive", c.finalDrive);
    setNumber(o, "driveline", "efficiency", c.efficiency);
    setNumber(o, "driveline", "max_clutch_torque_nm", c.maxClutchTorque);
    setNumber(o, "driveline", "gearbox_inertia_kg_m2", c.gearboxInertia);
    setNumber(o, "driveline", "max_brake_torque_nm", c.maxBrakeTorque);
    setNumber(o, "driveline", "front_torque_share", c.frontTorqueShare);
    setNumber(o, "driveline", "rear_lsd_stiffness_nm_s_rad", c.rearLsdStiffness);
    setNumber(o, "driveline", "rear_lsd_torque_capacity_nm", c.rearLsdTorqueCapacity);
    setNumber(o, "driveline", "front_lsd_stiffness_nm_s_rad", c.frontLsdStiffness);
    setNumber(o, "driveline", "front_lsd_torque_capacity_nm", c.frontLsdTorqueCapacity);
    setNumber(o, "driveline", "centre_lsd_stiffness_nm_s_rad", c.centreLsdStiffness);
    setNumber(o, "driveline", "centre_lsd_torque_capacity_nm", c.centreLsdTorqueCapacity);
}

void parseSteering(const Json::Object& o, SteeringOptions& c) {
    rejectUnknown(o, {"mode", "smoothing_s", "assist_limit_m_s2", "grip_margin",
                      "understeer_gradient", "yaw_rate_assist", "yaw_rate_gain",
                      "yaw_integral_gain", "yaw_trim_limit_rad"}, "steering");
    if (const auto it = o.find("mode"); it != o.end()) {
        const auto mode = it->second.string("steering.mode");
        if (mode == "raw") c.raw = true;
        else if (mode == "assisted") c.raw = false;
        else throw std::invalid_argument("steering.mode must be assisted or raw");
    }
    setNumber(o, "steering", "smoothing_s", c.smoothing);
    setNumber(o, "steering", "assist_limit_m_s2", c.assistLimit);
    setNumber(o, "steering", "grip_margin", c.gripMargin);
    setNumber(o, "steering", "understeer_gradient", c.understeerGradient);
    setBool(o, "steering", "yaw_rate_assist", c.yawRateAssist);
    setNumber(o, "steering", "yaw_rate_gain", c.yawRateGain);
    setNumber(o, "steering", "yaw_integral_gain", c.yawIntegralGain);
    setNumber(o, "steering", "yaw_trim_limit_rad", c.yawTrimLimit);
}

void parseTrack(const Json::Object& o, TrackConfig& c) {
    rejectUnknown(o, {"width_m", "surface_grip", "off_track_grip", "barrier_runoff_m", "centerline"}, "track");
    setNumber(o, "track", "width_m", c.width);
    setNumber(o, "track", "surface_grip", c.surfaceGrip);
    setNumber(o, "track", "off_track_grip", c.offTrackGrip);
    setNumber(o, "track", "barrier_runoff_m", c.barrierRunoff);
    if (const auto it = o.find("centerline"); it != o.end()) {
        const auto& entries = it->second.array("track.centerline");
        std::vector<TrackPoint> points;
        points.reserve(entries.size());
        for (std::size_t i = 0; i < entries.size(); ++i) {
            const auto context = "track.centerline[" + std::to_string(i) + "]";
            TrackPoint point;
            if (std::holds_alternative<Json::Array>(entries[i].value)) {
                const auto& row = entries[i].array(context);
                if (row.size() < 2 || row.size() > 4)
                    throw std::invalid_argument(context + " must have two to four numbers");
                point.x = row[0].number(context);
                point.y = row[1].number(context);
                if (row.size() >= 3) point.z = row[2].number(context);
                if (row.size() >= 4) point.banking = row[3].number(context);
            } else {
                const auto& row = entries[i].object(context);
                rejectUnknown(row, {"x_m", "y_m", "z_m", "banking_rad"}, context);
                const auto number = [&](std::string_view key, double& target) {
                    if (const auto field = row.find(key); field != row.end())
                        target = field->second.number(context + "." + std::string(key));
                };
                number("x_m", point.x);
                number("y_m", point.y);
                number("z_m", point.z);
                number("banking_rad", point.banking);
            }
            points.push_back(point);
        }
        c.centerline = std::move(points);
    }
}

} // namespace

void DrivePreset::validate() const {
    vehicle.validate();
    driveline.validate();
    track.validate();
    steering.validate();
}

DrivePreset defaultDrivePreset() {
    DrivePreset preset;
    preset.track = defaultTrackConfig();
    return preset;
}

DrivePreset parseDrivePreset(std::string_view document) {
    const auto root = Parser(document).parse().object("preset root");
    rejectUnknown(root, {"vehicle", "tire", "suspension", "driveline", "track", "steering"}, "preset");
    DrivePreset preset = defaultDrivePreset();
    if (const auto it = root.find("vehicle"); it != root.end())
        parseVehicle(it->second.object("vehicle"), preset.vehicle);
    if (const auto it = root.find("tire"); it != root.end())
        parseTire(it->second.object("tire"), preset.vehicle.tire);
    if (const auto it = root.find("suspension"); it != root.end())
        parseSuspension(it->second.object("suspension"), preset.vehicle);
    if (const auto it = root.find("driveline"); it != root.end())
        parseDriveline(it->second.object("driveline"), preset.driveline);
    if (const auto it = root.find("track"); it != root.end())
        parseTrack(it->second.object("track"), preset.track);
    if (const auto it = root.find("steering"); it != root.end())
        parseSteering(it->second.object("steering"), preset.steering);
    preset.validate();
    return preset;
}

DrivePreset loadDrivePreset(const std::filesystem::path& file) {
    std::ifstream input(file, std::ios::binary);
    if (!input) throw std::runtime_error("cannot read drive preset");
    std::ostringstream document;
    document << input.rdbuf();
    return parseDrivePreset(document.str());
}

std::string drivePresetJson(const DrivePreset& preset) {
    preset.validate();
    std::ostringstream out;
    out << std::setprecision(17);
    const auto& v = preset.vehicle;
    const auto& t = v.tire;
    out << "{\n";
    out << "  \"vehicle\": {\n";
    writeNumber(out, "mass_kg", v.mass); writeNumber(out, "yaw_inertia_kg_m2", v.yawInertia);
    writeNumber(out, "roll_inertia_kg_m2", v.rollInertia); writeNumber(out, "pitch_inertia_kg_m2", v.pitchInertia);
    writeNumber(out, "cg_to_front_m", v.cgToFront); writeNumber(out, "cg_to_rear_m", v.cgToRear);
    writeNumber(out, "track_width_m", v.trackWidth); writeNumber(out, "cg_height_m", v.cgHeight);
    writeNumber(out, "max_steer_angle_rad", v.maxSteerAngle);
    writeNumber(out, "wheel_inertia_kg_m2", v.wheelInertia);
    writeNumber(out, "max_brake_torque_nm", v.maxBrakeTorque);
    writeNumber(out, "brake_bias_front", v.brakeBiasFront);
    writeNumber(out, "handbrake_torque_nm", v.handbrakeTorque);
    writeNumber(out, "drag_area_m2", v.dragArea); writeNumber(out, "downforce_area_m2", v.downforceArea);
    writeNumber(out, "downforce_front_share", v.downforceFrontShare);
    writeNumber(out, "roll_stiffness_front", v.rollStiffnessFront);
    writeNumber(out, "air_density_kg_m3", v.airDensity, false);
    out << "  },\n  \"tire\": {\n";
    writeNumber(out, "radius_m", t.radius); writeNumber(out, "peak_friction", t.peakFriction);
    writeNumber(out, "peak_slip_ratio", t.peakSlipRatio); writeNumber(out, "peak_slip_angle_rad", t.peakSlipAngle);
    writeNumber(out, "shape_b", t.shapeB); writeNumber(out, "shape_c", t.shapeC);
    writeNumber(out, "shape_e", t.shapeE); writeNumber(out, "load_reference_n", t.loadReference);
    writeNumber(out, "load_sensitivity", t.loadSensitivity);
    writeNumber(out, "relaxation_length_m", t.relaxationLength);
    writeNumber(out, "low_speed_m_s", t.lowSpeed); writeNumber(out, "rolling_resistance", t.rollingResistance);
    writeNumber(out, "camber_stiffness", t.camberStiffness);
    writeNumber(out, "camber_grip_loss", t.camberGripLoss, false);
    out << "  },\n  \"suspension\": {\n";
    writeNumber(out, "unsprung_mass_kg", v.unsprungMass);
    writeNumber(out, "spring_rate_front_n_m", v.suspensionStiffnessFront);
    writeNumber(out, "spring_rate_rear_n_m", v.suspensionStiffnessRear);
    writeNumber(out, "damper_front_n_s_m", v.suspensionDampingFront);
    writeNumber(out, "damper_rear_n_s_m", v.suspensionDampingRear);
    writeNumber(out, "damper_compression_fraction", v.damperCompressionFraction);
    writeNumber(out, "damper_blowoff_velocity_m_s", v.damperBlowoffVelocity);
    writeNumber(out, "damper_blowoff_factor", v.damperBlowoffFactor);
    writeNumber(out, "anti_roll_front_n_m", v.antiRollStiffnessFront);
    writeNumber(out, "anti_roll_rear_n_m", v.antiRollStiffnessRear);
    writeNumber(out, "tire_vertical_stiffness_n_m", v.tireVerticalStiffness);
    writeNumber(out, "tire_vertical_damping_n_s_m", v.tireVerticalDamping);
    writeNumber(out, "max_compression_m", v.maxSuspensionCompression);
    writeNumber(out, "max_rebound_m", v.maxSuspensionRebound);
    writeNumber(out, "bump_stop_rate_n_m", v.bumpStopStiffness);
    writeNumber(out, "rebound_stop_rate_n_m", v.reboundStopStiffness);
    writeNumber(out, "bump_stop_damping_n_s_m", v.bumpStopDamping);
    writeNumber(out, "rebound_stop_damping_n_s_m", v.reboundStopDamping);
    writeNumber(out, "camber_gain_rad_m", v.suspensionCamberGain);
    writeNumber(out, "bump_steer_gain_rad_m", v.bumpSteerGain, false);
    out << "  },\n  \"driveline\": {\n";
    out << "    \"layout\": \"" << driveLayoutId(preset.driveline.layout) << "\",\n";
    out << "    \"gear_ratios\": [";
    for (std::size_t i = 0; i < preset.driveline.gearRatios.size(); ++i) {
        if (i) out << ", ";
        out << formatNumber(preset.driveline.gearRatios[i]);
    }
    out << "],\n";
    writeNumber(out, "reverse_ratio", preset.driveline.reverseRatio);
    writeNumber(out, "final_drive", preset.driveline.finalDrive);
    writeNumber(out, "efficiency", preset.driveline.efficiency);
    writeNumber(out, "max_clutch_torque_nm", preset.driveline.maxClutchTorque);
    writeNumber(out, "gearbox_inertia_kg_m2", preset.driveline.gearboxInertia);
    writeNumber(out, "max_brake_torque_nm", preset.driveline.maxBrakeTorque);
    writeNumber(out, "front_torque_share", preset.driveline.frontTorqueShare);
    writeNumber(out, "rear_lsd_stiffness_nm_s_rad", preset.driveline.rearLsdStiffness);
    writeNumber(out, "rear_lsd_torque_capacity_nm", preset.driveline.rearLsdTorqueCapacity);
    writeNumber(out, "front_lsd_stiffness_nm_s_rad", preset.driveline.frontLsdStiffness);
    writeNumber(out, "front_lsd_torque_capacity_nm", preset.driveline.frontLsdTorqueCapacity);
    writeNumber(out, "centre_lsd_stiffness_nm_s_rad", preset.driveline.centreLsdStiffness);
    writeNumber(out, "centre_lsd_torque_capacity_nm", preset.driveline.centreLsdTorqueCapacity, false);
    out << "  },\n  \"steering\": {\n";
    out << "    \"mode\": \"" << (preset.steering.raw ? "raw" : "assisted") << "\",\n";
    writeNumber(out, "smoothing_s", preset.steering.smoothing);
    writeNumber(out, "assist_limit_m_s2", preset.steering.assistLimit);
    writeNumber(out, "grip_margin", preset.steering.gripMargin);
    writeNumber(out, "understeer_gradient", preset.steering.understeerGradient);
    out << "    \"yaw_rate_assist\": " << (preset.steering.yawRateAssist ? "true" : "false") << ",\n";
    writeNumber(out, "yaw_rate_gain", preset.steering.yawRateGain);
    writeNumber(out, "yaw_integral_gain", preset.steering.yawIntegralGain);
    writeNumber(out, "yaw_trim_limit_rad", preset.steering.yawTrimLimit, false);
    out << "  },\n  \"track\": {\n";
    writeNumber(out, "width_m", preset.track.width);
    writeNumber(out, "surface_grip", preset.track.surfaceGrip);
    writeNumber(out, "off_track_grip", preset.track.offTrackGrip);
    writeNumber(out, "barrier_runoff_m", preset.track.barrierRunoff);
    out << "    \"centerline\": [\n";
    for (std::size_t i = 0; i < preset.track.centerline.size(); ++i) {
        const auto& p = preset.track.centerline[i];
        out << "      [" << formatNumber(p.x) << ", " << formatNumber(p.y) << ", "
            << formatNumber(p.z) << ", " << formatNumber(p.banking) << "]"
            << (i + 1 < preset.track.centerline.size() ? "," : "") << "\n";
    }
    out << "    ]\n  }\n}\n";
    return out.str();
}

void saveDrivePreset(const DrivePreset& preset, const std::filesystem::path& file) {
    std::ofstream out(file, std::ios::binary);
    if (!out) throw std::runtime_error("cannot write drive preset");
    out << drivePresetJson(preset);
    if (!out) throw std::runtime_error("drive preset write failed");
}

void applyDriveLayout(DrivePreset& preset, DriveLayout layout) {
    if (layout != DriveLayout::allWheelDrive && layout != DriveLayout::rearWheelDrive
        && layout != DriveLayout::frontWheelDrive)
        throw std::invalid_argument("driveline layout is invalid");
    DrivelineConfig updated = preset.driveline;
    updated.layout = layout;
    updated.validate();
    preset.driveline.layout = layout;
}

} // namespace kinetra
