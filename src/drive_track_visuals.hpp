#pragma once
// Procedural 3D track environment shared by the three selectable tracks:
// bounds-driven terrain following Track::surface heights, layered road/edge
// lines/kerbs/runoff/barriers, start/finish checker, grid boxes, gantry and
// deterministic track-specific scenery. Included inside the drive desktop
// translation unit after the mesh Builder and math types.

inline std::uint32_t twMix(std::uint32_t n) {
    n = (n ^ 61u) ^ (n >> 16);
    n += n << 3;
    n ^= n >> 4;
    n *= 0x27d4eb2du;
    n ^= n >> 15;
    return n;
}

inline float twHash01(std::uint32_t a, std::uint32_t b = 0u, std::uint32_t c = 0u) {
    std::uint32_t h = twMix(a * 0x9e3779b1u ^ (b + 0x85ebca6bu) * 0xc2b2ae35u ^ (c + 0x27d4eb2du));
    return static_cast<float>(h & 0x00ffffffu) / 16777216.0f;
}

inline bool twInsideLoop(const std::vector<TrackPoint>& polygon, double x, double y) {
    bool inside = false;
    const std::size_t n = polygon.size();
    if (n < 3) return false;
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        const bool crosses = ((a.y > y) != (b.y > y))
            && (x < (b.x - a.x) * (y - a.y) / ((b.y - a.y) == 0.0 ? 1e-12 : (b.y - a.y)) + a.x);
        if (crosses) inside = !inside;
    }
    return inside;
}

class TrackWorldGenerator {
public:
    TrackWorldGenerator(Builder& builder, const TrackConfig& config, TrackId id)
        : b_(builder), config_(config), id_(id), track_(config) {
        half_ = 0.5f * static_cast<float>(config.width);
        limit_ = static_cast<float>(track_.barrierLimit());
        length_ = track_.length();
        flat_ = true;
        for (const auto& p : config.centerline) {
            if (std::abs(p.z) > 1e-6 || std::abs(p.banking) > 1e-6) { flat_ = false; break; }
        }
        if (!flat_) {
            const std::size_t count = config.centerline.size();
            const std::size_t stride = std::max<std::size_t>(1, count / 96);
            for (std::size_t i = 0; i < count; i += stride)
                anchors_.push_back({config.centerline[i].x, config.centerline[i].y, config.centerline[i].z});
        }
        minX_ = maxX_ = static_cast<float>(config.centerline.front().x);
        minY_ = maxY_ = static_cast<float>(config.centerline.front().y);
        for (const auto& p : config.centerline) {
            minX_ = std::min(minX_, static_cast<float>(p.x));
            maxX_ = std::max(maxX_, static_cast<float>(p.x));
            minY_ = std::min(minY_, static_cast<float>(p.y));
            maxY_ = std::max(maxY_, static_cast<float>(p.y));
        }
    }

    void build() {
        buildTerrain();
        buildRoad();
        buildStartArea();
        buildDressing();
    }

private:
    struct Frame {
        float x{}, y{}, z{}, tx{1}, ty{}, lx{}, ly{1};
    };
    struct Clearing { float x{}, y{}, radius{}; };

    V3 offsetPoint(const Track::Sample& s, double lateral, double lift) const {
        const double lx = -s.tangentY, ly = s.tangentX;
        return {static_cast<float>(s.x + lx * lateral), static_cast<float>(s.y + ly * lateral),
                static_cast<float>(s.z + lateral * std::tan(s.banking) + lift)};
    }
    Frame frameAt(const Track::Sample& s) const {
        Frame f;
        f.x = static_cast<float>(s.x); f.y = static_cast<float>(s.y); f.z = static_cast<float>(s.z);
        f.tx = static_cast<float>(s.tangentX); f.ty = static_cast<float>(s.tangentY);
        f.lx = -f.ty; f.ly = f.tx;
        return f;
    }
    double idwZ(double x, double y) const {
        if (anchors_.empty()) return 0.010;
        double sumW = 0.0, sumZ = 0.0;
        for (const auto& a : anchors_) {
            const double dx = x - a[0], dy = y - a[1];
            const double w = 1.0 / (dx * dx + dy * dy + 35.384); // 6^2 radius blend
            sumW += w;
            sumZ += w * a[2];
        }
        return sumW > 0.0 ? sumZ / sumW : 0.0;
    }
    double terrainHeight(double x, double y) const {
        if (flat_) return -0.04;
        const auto projection = track_.project(x, y);
        const double road = projection.z + projection.lateral * std::tan(projection.banking);
        const double d = std::abs(projection.lateral);
        const double t = std::clamp((d - track_.barrierLimit()) / 18.0, 0.0, 1.0);
        const double blend = t * t * (3.0 - 2.0 * t);
        const double nearHeight = road - 0.085;
        const double farHeight = idwZ(x, y) - 0.06;
        return nearHeight * (1.0 - blend) + farHeight * blend;
    }
    double curvatureAt(double s) const {
        const auto before = track_.sample(s - 3.0);
        const auto after = track_.sample(s + 3.0);
        const double crossT = before.tangentX * after.tangentY - before.tangentY * after.tangentX;
        const double dotT = before.tangentX * after.tangentX + before.tangentY * after.tangentY;
        return std::atan2(crossT, dotT) / 6.0;
    }
    bool rectClear(double cx, double cy, double tx, double ty, double halfAlong, double halfLat,
                   double clearance) const {
        const double lx = -ty, ly = tx;
        for (int ia = -1; ia <= 1; ++ia) {
            for (int il = -1; il <= 1; ++il) {
                const double px = cx + tx * halfAlong * ia + lx * halfLat * il;
                const double py = cy + ty * halfAlong * ia + ly * halfLat * il;
                const auto projection = track_.project(px, py);
                if (projection.distance < track_.barrierLimit() + clearance) return false;
            }
        }
        return true;
    }
    bool blockedByClearing(double x, double y, double margin) const {
        for (const auto& clearing : clearings_) {
            const double dx = x - clearing.x, dy = y - clearing.y;
            if (dx * dx + dy * dy < (clearing.radius + margin) * (clearing.radius + margin)) return true;
        }
        return false;
    }

    // -----------------------------------------------------------------------
    // Terrain / ground
    // -----------------------------------------------------------------------
    void buildTerrain() {
        const float margin = 175.0f;
        const float x0 = minX_ - margin, x1 = maxX_ + margin;
        const float y0 = minY_ - margin, y1 = maxY_ + margin;
        int nx = 24, ny = 18;
        if (!flat_) { nx = 58; ny = 52; }
        else if (id_ == TrackId::drag) { nx = 36; ny = 14; }
        std::vector<float> heights(static_cast<std::size_t>((nx + 1) * (ny + 1)));
        for (int j = 0; j <= ny; ++j) {
            const double y = y0 + (y1 - y0) * static_cast<double>(j) / ny;
            for (int i = 0; i <= nx; ++i) {
                const double x = x0 + (x1 - x0) * static_cast<double>(i) / nx;
                heights[static_cast<std::size_t>(j * (nx + 1) + i)] = static_cast<float>(terrainHeight(x, y));
            }
        }
        auto point = [&](int i, int j) {
            const float x = x0 + (x1 - x0) * static_cast<float>(i) / static_cast<float>(nx);
            const float y = y0 + (y1 - y0) * static_cast<float>(j) / static_cast<float>(ny);
            return V3{x, y, heights[static_cast<std::size_t>(j * (nx + 1) + i)]};
        };
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const float tone = 0.84f + 0.30f * twHash01(static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(j), 11u);
                const float dry = 0.94f + 0.16f * twHash01(static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(j), 29u);
                Color grass = material(0.036f * tone * dry, 0.090f * tone, 0.034f * tone, 0.95f, 0.0f);
                b_.quad(point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1), grass, true);
            }
        }
    }

    // -----------------------------------------------------------------------
    // Road, edge lines, kerbs, run-off apron and barrier walls
    // -----------------------------------------------------------------------
    void buildRoad() {
        const int count = std::clamp(static_cast<int>(std::lround(length_ / 2.5)), 96, 1400);
        const Color whiteLine = material(0.86f, 0.88f, 0.90f, 0.38f, 0.0f, 1.0f, 0.15f);
        const Color kerbRed = material(0.68f, 0.035f, 0.028f, 0.40f, 0.0f, 1.0f, 0.28f);
        const Color kerbWhite = material(0.90f, 0.90f, 0.86f, 0.42f, 0.0f, 1.0f, 0.22f);
        const Color barrierRed = material(0.62f, 0.042f, 0.034f, 0.44f, 0.0f, 1.0f, 0.25f);
        const Color barrierWhite = material(0.86f, 0.87f, 0.85f, 0.44f, 0.0f, 1.0f, 0.22f);
        const Color barrierCap = material(0.46f, 0.48f, 0.50f, 0.76f, 0.0f);
        const Color barrierOuter = material(0.20f, 0.215f, 0.23f, 0.88f, 0.0f);
        const Color runoffAsphalt = material(0.055f, 0.058f, 0.062f, 0.88f, 0.0f);
        const Color runoffConcrete = material(0.165f, 0.172f, 0.180f, 0.86f, 0.0f);
        const Color gravel = material(0.255f, 0.195f, 0.115f, 0.95f, 0.0f);
        const Color runoffLine = material(0.56f, 0.58f, 0.60f, 0.62f, 0.0f);
        std::vector<Track::Sample> samples(static_cast<std::size_t>(count));
        std::vector<float> curvatures(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            const double s = length_ * static_cast<double>(i) / static_cast<double>(count);
            samples[static_cast<std::size_t>(i)] = track_.sample(s);
            curvatures[static_cast<std::size_t>(i)] = static_cast<float>(curvatureAt(s + 0.5 * length_ / count));
        }
        auto sampleAt = [&](int i) -> const Track::Sample& {
            return samples[static_cast<std::size_t>((i + count) % count)];
        };
        auto curvatureAt = [&](int i) -> float {
            return curvatures[static_cast<std::size_t>((i + count) % count)];
        };
        auto kerbWidth = [&](float curvature) -> double {
            const float magnitude = std::abs(curvature);
            if (magnitude < 1.0f / 120.0f) return 0.0;
            return magnitude > 1.0f / 48.0f ? 1.15 : 0.85;
        };
        for (int i = 0; i < count; ++i) {
            const Track::Sample& a = sampleAt(i);
            const Track::Sample& c = sampleAt(i + 1);
            const double midS = length_ * (static_cast<double>(i) + 0.5) / static_cast<double>(count);
            const float curvature = curvatureAt(i);
            const bool corner = kerbWidth(curvature) > 0.0;
            // Asphalt road ribbon with subtle deterministic resurfacing patches.
            const float tone = 0.90f + 0.20f * twHash01(static_cast<std::uint32_t>(i / 4), 7u, 3u);
            Color asphalt = material(0.021f * tone, 0.023f * tone, 0.027f * tone, 0.82f, 0.0f);
            const V3 aL = offsetPoint(a, half_, 0.005), aR = offsetPoint(a, -half_, 0.005);
            const V3 cL = offsetPoint(c, half_, 0.005), cR = offsetPoint(c, -half_, 0.005);
            b_.quad(aL, cL, cR, aR, asphalt, true);
            // Subtle asphalt seam/center worn band for visual texture.
            const Color wear = material(0.030f * tone, 0.032f * tone, 0.037f * tone, 0.86f, 0.0f);
            const double wearHalf = std::min(static_cast<double>(half_) * 0.45, 3.4);
            b_.quad(offsetPoint(a, wearHalf, 0.0062), offsetPoint(c, wearHalf, 0.0062),
                    offsetPoint(c, -wearHalf, 0.0062), offsetPoint(a, -wearHalf, 0.0062), wear, true);
            // Crisp white edge lines.
            const double lineWidth = 0.19;
            b_.quad(offsetPoint(a, half_ - 0.04, 0.012), offsetPoint(c, half_ - 0.04, 0.012),
                    offsetPoint(c, half_ - 0.04 - lineWidth, 0.012), offsetPoint(a, half_ - 0.04 - lineWidth, 0.012),
                    whiteLine, true);
            b_.quad(offsetPoint(a, -half_ + 0.04 + lineWidth, 0.012), offsetPoint(c, -half_ + 0.04 + lineWidth, 0.012),
                    offsetPoint(c, -half_ + 0.04, 0.012), offsetPoint(a, -half_ + 0.04, 0.012), whiteLine, true);
            // Drag-strip lane dashes along straight sections.
            if (id_ == TrackId::drag && std::abs(curvature) < 1.0f / 400.0f && std::fmod(midS, 9.0) < 4.4) {
                b_.quad(offsetPoint(a, 0.14, 0.011), offsetPoint(c, 0.14, 0.011),
                        offsetPoint(c, -0.14, 0.011), offsetPoint(a, -0.14, 0.011), whiteLine, true);
            }
            // Run-off apron (and GP gravel traps on the outside of corners).
            const double kd = kerbWidth(curvature);
            for (double side : {1.0, -1.0}) {
                const double edge = half_ + kd;
                Color apron = id_ == TrackId::drag ? runoffConcrete : runoffAsphalt;
                if (id_ == TrackId::gp && corner && std::abs(curvature) > 1.0f / 75.0f) {
                    const double outside = curvature > 0.0f ? -1.0 : 1.0; // positive left: outside is right (-1)
                    if (side == outside) apron = gravel;
                }
                const float apronTone = 0.92f + 0.16f * twHash01(static_cast<std::uint32_t>(i / 5), 3u, 17u);
                if (apron.r > 0.12f) apron = material(apron.r * apronTone, apron.g * apronTone, apron.b * apronTone, apron.rough, 0.0f);
                b_.quad(offsetPoint(a, side * edge, 0.002), offsetPoint(c, side * edge, 0.002),
                        offsetPoint(c, side * limit_, 0.002), offsetPoint(a, side * limit_, 0.002), apron, true);
                // Crisp thin line at the barrier base.
                if (side > 0.0)
                    b_.quad(offsetPoint(a, limit_ - 0.12, 0.004), offsetPoint(c, limit_ - 0.12, 0.004),
                            offsetPoint(c, limit_ - 0.22, 0.004), offsetPoint(a, limit_ - 0.22, 0.004), runoffLine, true);
            }
            // Red/white kerbs on high-curvature sections.
            if (corner) {
                const int block = static_cast<int>(std::floor(midS / 3.2));
                const Color kerb = (block % 2 == 0) ? kerbRed : kerbWhite;
                for (double side : {1.0, -1.0}) {
                    const double inner = half_;
                    const double outer = half_ + kd;
                    const double bevel = std::max(0.10, kd - 0.12);
                    b_.quad(offsetPoint(a, side * outer, 0.026), offsetPoint(c, side * outer, 0.026),
                            offsetPoint(c, side * inner, 0.026), offsetPoint(a, side * inner, 0.026), kerb, true);
                    const Color shade = (block % 2 == 0) ? material(0.48f, 0.028f, 0.022f, 0.40f, 0.0f)
                                                         : material(0.68f, 0.68f, 0.65f, 0.40f, 0.0f);
                    b_.quad(offsetPoint(a, side * (outer + 0.14), 0.048), offsetPoint(c, side * (outer + 0.14), 0.048),
                            offsetPoint(c, side * outer, 0.026), offsetPoint(a, side * outer, 0.026), shade, true);
                    (void)bevel;
                }
            }
            // Continuous red/white barrier walls with top cap and outer face.
            const int wallBlock = static_cast<int>(std::floor(midS / 6.0));
            const Color wallFace = (wallBlock % 2 == 0) ? barrierRed : barrierWhite;
            for (double side : {1.0, -1.0}) {
                const double innerLat = side * limit_;
                const double outerLat = side * (limit_ + 0.38);
                const V3 innerBottom0 = offsetPoint(a, innerLat, -0.14);
                const V3 innerBottom1 = offsetPoint(c, innerLat, -0.14);
                const V3 innerTop0 = offsetPoint(a, innerLat, 0.96);
                const V3 innerTop1 = offsetPoint(c, innerLat, 0.96);
                const V3 outerTop0 = offsetPoint(a, outerLat, 0.96);
                const V3 outerTop1 = offsetPoint(c, outerLat, 0.96);
                const V3 outerBottom0 = offsetPoint(a, outerLat, -1.35);
                const V3 outerBottom1 = offsetPoint(c, outerLat, -1.35);
                b_.quad(innerBottom0, innerBottom1, innerTop1, innerTop0, wallFace, false);
                b_.quad(innerTop0, innerTop1, outerTop1, outerTop0, barrierCap, true);
                b_.quad(outerBottom0, outerBottom1, outerTop1, outerTop0, barrierOuter, false);
            }
        }
        // Dashed white lane guide on GP/oval only handled above for drag; the
        // start/finish and kerbs are added in buildStartArea.
    }

    V3 localPoint(const Frame& frame, double along, double lateral, double z) const {
        return {frame.x + frame.tx * static_cast<float>(along) + frame.lx * static_cast<float>(lateral),
                frame.y + frame.ty * static_cast<float>(along) + frame.ly * static_cast<float>(lateral),
                frame.z + static_cast<float>(z)};
    }
    M4 frameRotation(const Frame& frame) const {
        return M4::rotZ(std::atan2(frame.ty, frame.tx));
    }
    V3 frameBoxCenter(const Frame& frame, double along, double lateral, double height) const {
        return localPoint(frame, along, lateral, height);
    }

    void buildStartArea() {
        const Frame frame = frameAt(track_.sample(0.0));
        // Start/finish checkered line.
        const Track::Sample a = track_.sample(-0.62), c = track_.sample(0.62);
        const int squares = std::clamp(static_cast<int>(std::lround(config_.width / 0.8)), 8, 22);
        for (int row = 0; row < 2; ++row) {
            const Track::Sample& sa = row == 0 ? a : track_.sample(0.0);
            const Track::Sample& sc = row == 0 ? track_.sample(0.0) : c;
            for (int col = 0; col < squares; ++col) {
                const double l0 = -half_ + static_cast<double>(config_.width) * col / squares;
                const double l1 = -half_ + static_cast<double>(config_.width) * (col + 1) / squares;
                const Color color = ((row + col) % 2 == 0) ? material(0.88f, 0.89f, 0.90f, 0.50f, 0.0f)
                                                           : material(0.022f, 0.023f, 0.026f, 0.55f, 0.0f);
                b_.quad(offsetPoint(sa, l1, 0.018), offsetPoint(sc, l1, 0.018),
                        offsetPoint(sc, l0, 0.018), offsetPoint(sa, l0, 0.018), color, true);
            }
        }
        // Start grid boxes behind the line (on the straight thanks to the
        // start-line placement along the main straight).
        const Color gridLine = material(0.84f, 0.86f, 0.88f, 0.45f, 0.0f, 1.0f, 0.12f);
        for (int stall = 0; stall < 6; ++stall) {
            const int rowIndex = stall / 2;
            const int colIndex = stall % 2;
            const double frontS = length_ - (11.0 + rowIndex * 9.0);
            const double backS = frontS - 4.4;
            const double centerLat = (colIndex == 0 ? 3.25 : -3.25);
            const double halfW = 1.35;
            const double lineT = 0.12;
            auto strip = [&](double s0, double s1, double lat0, double lat1) {
                const auto sA = track_.sample(s0), sB = track_.sample(s1);
                b_.quad(offsetPoint(sA, lat1, 0.014), offsetPoint(sB, lat1, 0.014),
                        offsetPoint(sB, lat0, 0.014), offsetPoint(sA, lat0, 0.014), gridLine, true);
            };
            // Front crossbar, two side rails and short rear ticks.
            strip(frontS, frontS - lineT, centerLat - halfW, centerLat + halfW);
            strip(backS, backS + lineT, centerLat - halfW, centerLat + halfW);
            strip(frontS, backS, centerLat + halfW - lineT, centerLat + halfW);
            strip(frontS, backS, centerLat - halfW, centerLat - halfW + lineT);
        }
        // Start gantry with checkered header and metal posts.
        const Color metal = material(0.075f, 0.082f, 0.095f, 0.30f, 0.72f, 1.0f, 0.25f);
        const Color footing = material(0.19f, 0.20f, 0.21f, 0.86f, 0.0f);
        const double postLat = half_ + 2.0;
        const float baseZ = frame.z;
        for (double side : {1.0, -1.0}) {
            const double lat = side * postLat;
            const V3 foot = localPoint(frame, 0.0, lat, 0.18);
            b_.box(foot, {0.34f, 0.34f, 0.24f}, footing);
            const V3 post = localPoint(frame, 0.0, lat, 2.82);
            b_.box(post, {0.17f, 0.17f, 2.75f}, metal);
            // thin diagonal brace toward the beam
            const V3 braceBottom = localPoint(frame, 0.0, lat - side * 0.85, 5.35);
            const V3 braceTop = localPoint(frame, 0.0, lat, 5.55);
            b_.box((braceBottom + braceTop) * 0.5f, {0.075f, 0.075f, 0.62f}, metal,
                   frameRotation(frame) * M4::rotY(side * 0.78f));
        }
        const float beamZ = baseZ + 5.62f;
        const V3 beamCenter{frame.x, frame.y, beamZ};
        const M4 beamRot = frameRotation(frame);
        b_.box(beamCenter, {static_cast<float>(postLat + 0.6), 0.20f, 0.26f}, metal, beamRot);
        // Second thin lower rail for a truss feel.
        b_.box({frame.x, frame.y, beamZ - 0.62f}, {static_cast<float>(postLat + 0.2), 0.08f, 0.07f}, metal, beamRot);
        // Checkered header on both faces.
        const int cols = 16;
        const float headerLeft = -static_cast<float>(half_ + 1.85f);
        const float headerRight = static_cast<float>(half_ + 1.85f);
        const float squareW = (headerRight - headerLeft) / static_cast<float>(cols);
        const float headerH = 0.92f;
        const V3 left{frame.lx, frame.ly, 0.0f};
        const V3 tangent{frame.tx, frame.ty, 0.0f};
        for (int row = 0; row < 2; ++row) {
            for (int col = 0; col < cols; ++col) {
                const Color square = ((row + col) % 2 == 0) ? material(0.88f, 0.89f, 0.90f, 0.48f, 0.0f)
                                                            : material(0.025f, 0.027f, 0.030f, 0.55f, 0.0f);
                const float t0 = headerLeft + col * squareW;
                const float t1 = t0 + squareW;
                const float z0 = row == 0 ? beamZ - headerH * 0.5f : beamZ;
                const float z1 = row == 0 ? beamZ : beamZ + headerH * 0.5f;
                for (float face : {-0.225f, 0.225f}) {
                    const V3 off = tangent * face;
                    const V3 p0 = beamCenter + off + left * t0 + V3{0, 0, z0 - beamZ};
                    const V3 p1 = beamCenter + off + left * t1 + V3{0, 0, z0 - beamZ};
                    const V3 p2 = beamCenter + off + left * t1 + V3{0, 0, z1 - beamZ};
                    const V3 p3 = beamCenter + off + left * t0 + V3{0, 0, z1 - beamZ};
                    b_.quad(p0, p1, p2, p3, square, false);
                }
            }
        }
        // Start light pods along the top beam with warm emissive lenses.
        const Color pod = material(0.045f, 0.050f, 0.056f, 0.34f, 0.58f);
        const Color warmLens = material(1.0f, 0.72f, 0.30f, 0.24f, 0.10f, 1.0f, 0.0f, 0.75f);
        const Color amberLens = material(1.0f, 0.38f, 0.06f, 0.24f, 0.10f, 1.0f, 0.0f, 0.70f);
        for (int k = 0; k < 5; ++k) {
            const float lateral = static_cast<float>(-half_ + 2.0 + k * (config_.width - 4.0) / 4.0);
            const V3 center = beamCenter + left * lateral + V3{0, 0, 0.36f};
            b_.box(center, {0.16f, 0.12f, 0.10f}, pod, beamRot);
            for (float face : {-1.0f, 1.0f}) {
                const V3 lens = center + tangent * (face * 0.165f);
                b_.box(lens, {0.014f, 0.085f, 0.055f}, (k < 2) ? amberLens : warmLens, beamRot);
            }
        }
    }

    // -----------------------------------------------------------------------
    // Scenery / props
    // -----------------------------------------------------------------------
    bool addGrandstand(double s, double alongOffset, int side, double length, double depth, std::uint32_t seed) {
        const Frame frame = frameAt(track_.sample(s));
        const double latCenter = side * (limit_ + 6.0 + depth * 0.5);
        const double cx = frame.x + frame.tx * alongOffset + frame.lx * latCenter;
        const double cy = frame.y + frame.ty * alongOffset + frame.ly * latCenter;
        if (!rectClear(cx, cy, frame.tx, frame.ty, length * 0.5 + 0.5, depth * 0.5 + 0.5, 1.0)) return false;
        const double gz = terrainHeight(cx, cy);
        const M4 rot = frameRotation(frame);
        auto placeBox = [&](double localAlong, double localLat, double height, V3 half, Color color) {
            const V3 center{frame.x + frame.tx * static_cast<float>(alongOffset + localAlong)
                                + frame.lx * static_cast<float>(localLat),
                            frame.y + frame.ty * static_cast<float>(alongOffset + localAlong)
                                + frame.ly * static_cast<float>(localLat),
                            static_cast<float>(gz + height)};
            b_.box(center, half, color, rot);
        };
        const Color concrete = material(0.24f, 0.25f, 0.27f, 0.88f, 0.0f);
        const Color darkConcrete = material(0.13f, 0.14f, 0.155f, 0.88f, 0.0f);
        const Color roof = material(0.38f, 0.41f, 0.45f, 0.36f, 0.45f, 1.0f, 0.25f);
        const Color post = material(0.080f, 0.090f, 0.10f, 0.34f, 0.66f);
        const Color fascia = material(0.05f, 0.26f, 0.25f, 0.44f, 0.28f, 1.0f, 0.20f);
        placeBox(0.0, latCenter, -0.10, {static_cast<float>(length * 0.5 + 0.55),
                                          static_cast<float>(depth * 0.5 + 0.55), 0.45f}, concrete);
        const double rowDepth = depth / 6.0;
        const std::array<Color, 4> seatColors{{
            material(0.36f, 0.055f, 0.060f, 0.82f, 0.0f),
            material(0.055f, 0.105f, 0.27f, 0.82f, 0.0f),
            material(0.56f, 0.57f, 0.58f, 0.82f, 0.0f),
            material(0.44f, 0.25f, 0.055f, 0.82f, 0.0f),
        }};
        const int seatSegments = std::clamp(static_cast<int>(length / 6.5), 4, 12);
        for (int row = 0; row < 6; ++row) {
            const double topZ = 0.55 + row * 0.55;
            const double localLat = side * (limit_ + 6.0 + (row + 0.5) * rowDepth);
            placeBox(0.0, localLat, topZ - (topZ + 0.6) * 0.5,
                     {static_cast<float>(length * 0.5), static_cast<float>(rowDepth * 0.5 - 0.05),
                      static_cast<float>((topZ + 0.6) * 0.5)}, concrete);
            for (int seg = 0; seg < seatSegments; ++seg) {
                const double localAlong = -length * 0.5 + (seg + 0.5) * length / seatSegments;
                const auto colorIndex = static_cast<int>(twHash01(seed + static_cast<std::uint32_t>(row * 131 + seg * 17),
                                                                  5u, 9u) * 4.0f) % 4;
                placeBox(localAlong, localLat, topZ + 0.14,
                         {static_cast<float>(length / (2.0 * seatSegments) - 0.13),
                          static_cast<float>(rowDepth * 0.27), 0.10f}, seatColors[static_cast<std::size_t>(colorIndex)]);
            }
        }
        // Back wall.
        placeBox(0.0, side * (limit_ + 6.0 + depth + 0.22), 1.55,
                 {static_cast<float>(length * 0.5 + 0.35), 0.24f, 2.20f}, darkConcrete);
        // Roof canopy + fascia + columns.
        placeBox(0.0, side * (limit_ + 6.0 + depth * 0.5 - 0.4), 7.02,
                 {static_cast<float>(length * 0.5 + 0.65), static_cast<float>(depth * 0.5 + 1.15), 0.15f}, roof);
        placeBox(0.0, side * (limit_ + 6.0 - 1.35), 6.74,
                 {static_cast<float>(length * 0.5 + 0.65), 0.10f, 0.18f}, fascia);
        for (int k = 0; k < 4; ++k) {
            const double localAlong = -length * 0.5 + 0.35 + k * (length - 0.7) / 3.0;
            placeBox(localAlong, side * (limit_ + 6.0 + depth + 0.08), 3.15,
                     {0.16f, 0.16f, 3.75f}, post);
        }
        for (double localAlong : {-length * 0.5 + 0.35, length * 0.5 - 0.35}) {
            placeBox(localAlong, side * (limit_ + 6.0 + 0.35), 3.15,
                     {0.16f, 0.16f, 3.75f}, post);
        }
        clearings_.push_back({static_cast<float>(cx), static_cast<float>(cy),
                              static_cast<float>(std::hypot(length * 0.5, depth * 0.5) + 5.0)});
        return true;
    }
    bool placeStand(double s, double alongOffset, int preferSide, double length, double depth, std::uint32_t seed) {
        if (addGrandstand(s, alongOffset, preferSide, length, depth, seed)) return true;
        return addGrandstand(s, alongOffset, -preferSide, length, depth, seed);
    }

    void addMarshalPost(double s, int preferSide, std::uint32_t seed) {
        for (int attempt = 0; attempt < 3; ++attempt) {
            const Frame frame = frameAt(track_.sample(s + attempt * 7.0));
            const int side = (preferSide > 0 ? 1 : -1) * (attempt % 2 == 0 ? 1 : -1);
            const double latCenter = side * (limit_ + 4.6);
            const double cx = frame.x + frame.lx * latCenter;
            const double cy = frame.y + frame.ly * latCenter;
            if (!rectClear(cx, cy, frame.tx, frame.ty, 1.35, 1.35, 0.9)) continue;
            const double gz = terrainHeight(cx, cy);
            const M4 rot = frameRotation(frame);
            auto place = [&](double localAlong, double localLat, double height, V3 half, Color color) {
                const V3 center{frame.x + frame.tx * static_cast<float>(localAlong) + frame.lx * static_cast<float>(localLat),
                                frame.y + frame.ty * static_cast<float>(localAlong) + frame.ly * static_cast<float>(localLat),
                                static_cast<float>(gz + height)};
                b_.box(center, half, color, rot);
            };
            const Color wall = material(0.36f, 0.37f, 0.39f, 0.84f, 0.0f);
            const Color roofColor = material(0.70f, 0.71f, 0.73f, 0.44f, 0.35f, 1.0f, 0.25f);
            const Color orange = material(0.92f, 0.30f, 0.045f, 0.45f, 0.0f, 1.0f, 0.35f);
            place(0.0, latCenter, -0.18, {1.35f, 1.35f, 0.30f}, material(0.16f, 0.17f, 0.18f, 0.9f, 0.0f));
            place(0.0, latCenter, 1.25, {0.96f, 0.96f, 1.15f}, wall);
            place(0.0, latCenter, 2.56, {1.20f, 1.20f, 0.10f}, roofColor);
            place(0.0, latCenter - side * 0.99, 1.72, {0.52f, 0.06f, 0.26f}, orange);
            place(0.25, latCenter - side * 1.01, 0.70, {0.32f, 0.04f, 0.24f}, material(0.04f, 0.065f, 0.085f, 0.18f, 0.35f));
            clearings_.push_back({static_cast<float>(cx), static_cast<float>(cy), 5.0f});
            (void)seed;
            return;
        }
    }

    void addDistanceBoard(double s, int preferSide, std::uint32_t seed) {
        const Frame frame = frameAt(track_.sample(s));
        int side = preferSide;
        double latCenter = side * (limit_ + 3.4);
        double cx = frame.x + frame.lx * static_cast<float>(latCenter);
        double cy = frame.y + frame.ly * static_cast<float>(latCenter);
        if (!rectClear(cx, cy, frame.tx, frame.ty, 0.35, 0.95, 0.8)) {
            side = -side;
            latCenter = side * (limit_ + 3.4);
            cx = frame.x + frame.lx * static_cast<float>(latCenter);
            cy = frame.y + frame.ly * static_cast<float>(latCenter);
            if (!rectClear(cx, cy, frame.tx, frame.ty, 0.35, 0.95, 0.8)) return;
        }
        const double gz = terrainHeight(cx, cy);
        const M4 rot = frameRotation(frame);
        auto place = [&](double localAlong, double localLat, double height, V3 half, Color color) {
            const V3 center{frame.x + frame.tx * static_cast<float>(localAlong) + frame.lx * static_cast<float>(localLat),
                            frame.y + frame.ty * static_cast<float>(localAlong) + frame.ly * static_cast<float>(localLat),
                            static_cast<float>(gz + height)};
            b_.box(center, half, color, rot);
        };
        const Color steel = material(0.09f, 0.10f, 0.11f, 0.38f, 0.62f);
        const Color panel = material(0.88f, 0.89f, 0.90f, 0.42f, 0.0f, 1.0f, 0.2f);
        const Color red = material(0.78f, 0.05f, 0.04f, 0.42f, 0.0f, 1.0f, 0.2f);
        const Color amber = material(0.92f, 0.64f, 0.06f, 0.42f, 0.0f, 1.0f, 0.2f);
        const Color dark = material(0.03f, 0.032f, 0.036f, 0.50f, 0.0f);
        place(0.0, latCenter - 0.55, 0.85, {0.07f, 0.07f, 1.05f}, steel);
        place(0.0, latCenter + 0.55, 0.85, {0.07f, 0.07f, 1.05f}, steel);
        place(0.0, latCenter, 1.78, {0.09f, 0.80f, 0.50f}, panel);
        for (int face : {-1, 1}) {
            const double localAlong = face * 0.105;
            place(localAlong, latCenter - 0.44, 1.78, {0.025f, 0.17f, 0.27f}, red);
            place(localAlong, latCenter, 1.78, {0.025f, 0.17f, 0.27f}, amber);
            place(localAlong, latCenter + 0.44, 1.78, {0.025f, 0.17f, 0.27f}, dark);
        }
        clearings_.push_back({static_cast<float>(cx), static_cast<float>(cy), 4.0f});
        (void)seed;
    }

    void addTimingTower(double s, double alongCenter, int preferSide) {
        for (int attempt = 0; attempt < 2; ++attempt) {
            const int side = attempt == 0 ? preferSide : -preferSide;
            const Frame frame = frameAt(track_.sample(s));
            const float length = 9.0f, depth = 7.0f;
            const double latCenter = side * (limit_ + 5.0 + depth * 0.5);
            const double cx = frame.x + frame.tx * alongCenter + frame.lx * latCenter;
            const double cy = frame.y + frame.ty * alongCenter + frame.ly * latCenter;
            if (!rectClear(cx, cy, frame.tx, frame.ty, length * 0.5 + 0.4, depth * 0.5 + 0.4, 1.2)) continue;
            const double gz = terrainHeight(cx, cy);
            const M4 rot = frameRotation(frame);
            auto place = [&](double localAlong, double localLat, double height, V3 half, Color color) {
                const V3 center{frame.x + frame.tx * static_cast<float>(alongCenter + localAlong)
                                    + frame.lx * static_cast<float>(localLat),
                                frame.y + frame.ty * static_cast<float>(alongCenter + localAlong)
                                    + frame.ly * static_cast<float>(localLat),
                                static_cast<float>(gz + height)};
                b_.box(center, half, color, rot);
            };
            const Color concrete = material(0.30f, 0.31f, 0.33f, 0.86f, 0.0f);
            const Color darkConcrete = material(0.13f, 0.14f, 0.15f, 0.86f, 0.0f);
            const Color glass = material(0.020f, 0.070f, 0.13f, 0.08f, 0.65f, 1.0f, 0.25f);
            const Color steel = material(0.09f, 0.10f, 0.11f, 0.32f, 0.70f);
            const Color roof = material(0.40f, 0.43f, 0.47f, 0.38f, 0.40f, 1.0f, 0.25f);
            place(0.0, latCenter, 6.0, {4.5f, 3.5f, 6.45f}, concrete);
            place(0.0, latCenter, -0.25, {5.0f, 4.0f, 0.45f}, darkConcrete);
            for (double level : {4.4, 8.1}) {
                place(0.0, latCenter, level, {4.58f, 3.58f, 0.68f}, glass);
                place(0.0, latCenter, level - 0.85, {4.64f, 3.64f, 0.12f}, darkConcrete);
            }
            place(0.0, latCenter, 12.85, {5.05f, 4.05f, 0.30f}, roof);
            place(0.0, latCenter, 13.35, {0.18f, 0.18f, 0.9f}, steel);
            place(0.08, latCenter, 14.15, {0.5f, 0.08f, 0.08f}, material(0.75f, 0.12f, 0.07f, 0.5f, 0.0f));
            // Corner columns and checkered timing band on the track-facing face.
            for (double ca : {-4.25, 4.25}) for (double cl : {-3.25, 3.25}) {
                place(ca, latCenter + cl, 6.0, {0.22f, 0.22f, 6.35f}, steel);
            }
            const double frontLat = latCenter - side * (depth * 0.5 + 0.06);
            for (int k = 0; k < 8; ++k) {
                const Color checker = k % 2 == 0 ? material(0.88f, 0.89f, 0.90f, 0.48f, 0.0f)
                                                 : material(0.03f, 0.032f, 0.035f, 0.55f, 0.0f);
                place(-3.15 + k * 0.9, frontLat, 11.35, {0.42f, 0.06f, 0.32f}, checker);
            }
            // Drag start light column facing the lanes.
            const double lightLat = latCenter - side * (depth * 0.5 + 0.22);
            place(2.75, lightLat, 4.15, {0.50f, 0.06f, 1.25f}, darkConcrete);
            place(2.75, lightLat - side * 0.07, 4.95, {0.34f, 0.05f, 0.25f}, material(0.86f, 0.05f, 0.035f, 0.25f, 0.0f, 1.0f, 0.0f, 0.45f));
            place(2.75, lightLat - side * 0.07, 4.15, {0.34f, 0.05f, 0.25f}, material(0.98f, 0.56f, 0.04f, 0.25f, 0.0f, 1.0f, 0.0f, 0.40f));
            place(2.75, lightLat - side * 0.07, 3.35, {0.34f, 0.05f, 0.25f}, material(0.05f, 0.82f, 0.18f, 0.25f, 0.0f, 1.0f, 0.0f, 0.45f));
            clearings_.push_back({static_cast<float>(cx), static_cast<float>(cy), 12.5f});
            return;
        }
    }

    void addTyreWallCluster(double startS, double spacing, int count, int seed) {
        for (int step = 0; step < count; ++step) {
            const double s = startS + step * spacing;
            const Frame frame = frameAt(track_.sample(s));
            for (double side : {1.0, -1.0}) {
                const double lat = side * (limit_ + 0.38 + 0.40);
                const float x = frame.x + frame.lx * static_cast<float>(lat);
                const float y = frame.y + frame.ly * static_cast<float>(lat);
                const float gz = static_cast<float>(terrainHeight(x, y));
                const int height = 2 + static_cast<int>(twHash01(static_cast<std::uint32_t>(step), static_cast<std::uint32_t>(seed), 3u) * 2.0f);
                for (int level = 0; level < height; ++level) {
                    const bool painted = level == height - 1 && (step + seed) % 4 == 0;
                    Color tyre = painted ? ((step / 2) % 2 == 0 ? material(0.82f, 0.83f, 0.84f, 0.82f, 0.0f)
                                                                : material(0.66f, 0.045f, 0.038f, 0.82f, 0.0f))
                                         : material(0.022f, 0.024f, 0.027f, 0.88f, 0.0f);
                    const float z0 = gz + 0.02f + level * 0.315f;
                    b_.cylinder({x, y, z0}, {x, y, z0 + 0.285f}, 0.37f, 0.37f, 8, tyre, true);
                }
            }
        }
    }

    void addTree(float x, float y, float scale, std::uint32_t seed) {
        const float gz = static_cast<float>(terrainHeight(x, y)) - 0.10f;
        const float tone = 0.82f + 0.34f * twHash01(seed, 13u, 7u);
        const Color trunk = material(0.18f * tone, 0.12f * tone, 0.075f * tone, 0.92f, 0.0f);
        const Color foliageA = material(0.038f * tone, 0.130f * tone, 0.052f * tone, 0.88f, 0.0f);
        const Color foliageB = material(0.055f * tone, 0.165f * tone, 0.070f * tone, 0.88f, 0.0f);
        const float trunkHeight = 2.2f * scale;
        b_.cylinder({x, y, gz}, {x, y, gz + trunkHeight}, 0.22f * scale, 0.13f * scale, 6, trunk, false);
        const bool round = twHash01(seed, 29u, 1u) > 0.72f;
        if (round) {
            b_.sphere({x, y, gz + 3.4f * scale}, 1.85f * scale, foliageA, 8, 5);
            b_.sphere({x + 0.9f * scale, y - 0.4f * scale, gz + 3.0f * scale}, 1.25f * scale, foliageB, 7, 4);
            b_.sphere({x - 0.8f * scale, y + 0.6f * scale, gz + 4.1f * scale}, 1.15f * scale, foliageB, 7, 4);
        } else {
            b_.cylinder({x, y, gz + 1.55f * scale}, {x, y, gz + 4.6f * scale}, 1.75f * scale, 0.0f, 8, foliageA, false);
            b_.cylinder({x, y, gz + 3.25f * scale}, {x, y, gz + 6.5f * scale}, 1.28f * scale, 0.0f, 8, foliageB, false);
        }
    }

    void scatterTrees() {
        const float margin = 108.0f;
        const float x0 = minX_ - margin, x1 = maxX_ + margin;
        const float y0 = minY_ - margin, y1 = maxY_ + margin;
        float cell = 19.0f, probability = 0.34f;
        if (id_ == TrackId::oval) { cell = 23.0f; probability = 0.42f; }
        else if (id_ == TrackId::drag) { cell = 42.0f; probability = 0.16f; }
        const int nx = std::max(1, static_cast<int>(std::ceil((x1 - x0) / cell)));
        const int ny = std::max(1, static_cast<int>(std::ceil((y1 - y0) / cell)));
        const bool canInfield = id_ == TrackId::gp;
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const std::uint32_t ci = static_cast<std::uint32_t>(i), cj = static_cast<std::uint32_t>(j);
                if (twHash01(ci, cj, 91u) > probability) continue;
                const float x = x0 + (static_cast<float>(i) + 0.16f + 0.68f * twHash01(ci, cj, 101u)) * cell;
                const float y = y0 + (static_cast<float>(j) + 0.16f + 0.68f * twHash01(ci, cj, 111u)) * cell;
                if (!canInfield && twInsideLoop(config_.centerline, x, y)) continue;
                const auto projection = track_.project(x, y);
                if (projection.distance < track_.barrierLimit() + 6.2) continue;
                if (blockedByClearing(x, y, 2.2)) continue;
                const float scale = 0.78f + 0.62f * twHash01(ci, cj, 131u);
                addTree(x, y, scale, (ci * 73856093u) ^ (cj * 19349663u));
            }
        }
    }

    void buildDressing() {
        if (id_ == TrackId::oval) {
            placeStand(0.0, 40.0, -1, 40.116, 10.0, 11u);
            placeStand(length_ * 0.5, 0.0, -1, 34.0, 9.0, 23u);
        } else if (id_ == TrackId::gp) {
            placeStand(0.0, 55.0, 1, 46.0, 11.0, 31u);
            placeStand(length_ * 0.41, 0.0, -1, 36.0, 10.0, 43u);
            placeStand(length_ * 0.69, 0.0, 1, 34.0, 10.0, 57u);
            const std::array<double, 8> marshalS{{length_ * 0.085, length_ * 0.19, length_ * 0.30, length_ * 0.42,
                                                  length_ * 0.53, length_ * 0.64, length_ * 0.77, length_ * 0.90}};
            for (std::size_t i = 0; i < marshalS.size(); ++i)
                addMarshalPost(marshalS[i], (i % 2 == 0) ? -1 : 1, static_cast<std::uint32_t>(i));
            const std::array<double, 7> boardS{{length_ * 0.135, length_ * 0.235, length_ * 0.325, length_ * 0.44,
                                                length_ * 0.545, length_ * 0.66, length_ * 0.78}};
            for (std::size_t i = 0; i < boardS.size(); ++i) {
                const float curvature = static_cast<float>(curvatureAt(boardS[i]));
                const int outside = curvature > 0.0f ? -1 : 1;
                addDistanceBoard(boardS[i], outside, static_cast<std::uint32_t>(i + 5));
            }
        } else {
            addTimingTower(0.0, 38.0, 1);
            placeStand(0.0, 98.0, 1, 48.0, 11.0, 71u);
            addTyreWallCluster(24.0, 1.18, 8, 5);
            addTyreWallCluster(1458.0, 1.18, 8, 9);
        }
        scatterTrees();
    }

    Builder& b_;
    const TrackConfig& config_;
    TrackId id_;
    Track track_;
    bool flat_{};
    float half_{};
    float limit_{};
    double length_{};
    float minX_{}, maxX_{}, minY_{}, maxY_{};
    std::vector<std::array<double, 3>> anchors_;
    std::vector<Clearing> clearings_;
};
