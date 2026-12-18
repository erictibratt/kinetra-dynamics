#pragma once
// High-end HUD track map: rounded glass panel, title/length, mitered ribbon
// road using real track width with minimum legible width, layered borders,
// corner kerbs, checkered start bar, sector ticks, compass, rotated car
// chevron and optional ghost path/marker. Included inside the drive desktop
// translation unit after the HUD primitive helpers and Track/LapGhost types.

struct MinimapPanelLayout {
    bool visible{};
    float x{}, y{}, w{}, h{};
};

inline MinimapPanelLayout minimapPanelLayout(float width, float height, bool hasTrack) {
    MinimapPanelLayout layout;
    constexpr float sidebar = 342.0f;
    const float sx = width - sidebar;
    if (!hasTrack || sx <= 230.0f || height <= 190.0f) return layout;
    float w = std::clamp(width * 0.20f, 228.0f, 300.0f);
    float h = std::clamp(w * 0.66f, 152.0f, 204.0f);
    if (h > height - 36.0f) h = std::max(120.0f, height - 36.0f);
    layout.visible = true;
    layout.x = 18.0f;
    layout.y = height - h - 18.0f;
    layout.w = w;
    layout.h = h;
    return layout;
}

inline void mmTriangle(Builder& b, float ax, float ay, float bx, float by, float cx, float cy, Color c) {
    const V3 n{0, 0, 1};
    b.vertex({ax, ay, 0}, n, c);
    b.vertex({bx, by, 0}, n, c);
    b.vertex({cx, cy, 0}, n, c);
}

inline void mmQuad(Builder& b, float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy, Color c) {
    mmTriangle(b, ax, ay, bx, by, cx, cy, c);
    mmTriangle(b, ax, ay, cx, cy, dx, dy, c);
}

inline void mmRoundedRect(Builder& b, float x, float y, float w, float h, float radius, Color c) {
    radius = std::clamp(radius, 0.0f, std::min(w, h) * 0.5f);
    constexpr int segments = 5;
    std::vector<std::pair<float, float>> outline;
    outline.reserve(4 * (segments + 1));
    auto corner = [&](float cx, float cy, float startAngle) {
        for (int i = 0; i <= segments; ++i) {
            const float angle = startAngle + (pi * 0.5f) * static_cast<float>(i) / segments;
            outline.emplace_back(cx + std::cos(angle) * radius, cy + std::sin(angle) * radius);
        }
    };
    corner(x + w - radius, y + radius, -pi * 0.5f);
    corner(x + w - radius, y + h - radius, 0.0f);
    corner(x + radius, y + h - radius, pi * 0.5f);
    corner(x + radius, y + radius, pi);
    const float cx = x + w * 0.5f, cy = y + h * 0.5f;
    for (std::size_t i = 0; i < outline.size(); ++i) {
        const auto& a = outline[i];
        const auto& d = outline[(i + 1) % outline.size()];
        mmTriangle(b, cx, cy, a.first, a.second, d.first, d.second, c);
    }
}

class MinimapGeometry {
public:
    void clear() {
        label_.clear();
        idName_.clear();
        path_.clear();
        cache_.clear();
        cachedW_ = cachedH_ = -1.0f;
        cachedX_ = cachedY_ = 0.0f;
        length_ = 0.22;
        ++revision_;
    }

    void build(const Track& track, std::string_view label, std::string_view idName) {
        clear();
        label_.assign(label);
        idName_.assign(idName);
        width_ = track.width();
        length_ = track.length();
        const int count = std::clamp(static_cast<int>(std::lround(length_ / 5.0)), 140, 420);
        path_.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            const double s = length_ * static_cast<double>(i) / static_cast<double>(count);
            const auto sample = track.sample(s);
            const auto before = track.sample(s - 3.0);
            const auto after = track.sample(s + 3.0);
            const double crossTangent = before.tangentX * after.tangentY - before.tangentY * after.tangentX;
            const double dotTangent = before.tangentX * after.tangentX + before.tangentY * after.tangentY;
            PathPoint point;
            point.x = static_cast<float>(sample.x);
            point.y = static_cast<float>(sample.y);
            point.tangentX = static_cast<float>(sample.tangentX);
            point.tangentY = static_cast<float>(sample.tangentY);
            point.s = static_cast<float>(s);
            point.curvature = static_cast<float>(std::atan2(crossTangent, dotTangent) / 6.0);
            path_.push_back(point);
        }
        float minX = path_.front().x, maxX = minX, minY = path_.front().y, maxY = minY;
        for (const auto& p : path_) {
            minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
            minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
        }
        const float margin = static_cast<float>(width_ * 0.5) + static_cast<float>(width_ * 0.25) + 2.0f;
        worldMinX_ = minX - margin; worldMaxX_ = maxX + margin;
        worldMinY_ = minY - margin; worldMaxY_ = maxY + margin;
    }

    bool empty() const { return path_.empty(); }
    std::uint64_t revision() const { return revision_; }
    const std::vector<Vtx>& staticVertices() const { return cache_; }

    void prepare(const MinimapPanelLayout& layout) {
        if (path_.empty() || !layout.visible) return;
        if (layout.w != cachedW_ || layout.h != cachedH_ || layout.x != cachedX_ || layout.y != cachedY_)
            rebuildCache(layout);
    }

    // Live map layer: title/length text, compass label, ghost path/marker and
    // the rotated car chevron. The static panel/ribbon cache is uploaded to its
    // own VBO by the renderer (see prepare()/staticVertices()/revision()).
    void draw(Builder& b, const FontAtlasInfo& font, const MinimapPanelLayout& layout,
              float carX, float carY, float carYaw, double lapTime,
              const LapGhost& ghost, bool ghostAvailable) {
        if (path_.empty() || !layout.visible) return;
        const Color panelWhite{0.92f, 0.96f, 0.99f, 1.0f};
        const Color muted{0.58f, 0.67f, 0.74f, 1.0f};
        const Color accent{0.34f, 0.88f, 0.80f, 1.0f};
        const Color amber{0.98f, 0.68f, 0.29f, 1.0f};
        const Color ghostColor{0.36f, 0.80f, 0.97f, 0.86f};
        // Title and length.
        addText(b, font, layout.x + 21.0f, layout.y + 8.0f, 1.42f, label_, accent);
        const std::string lengthText = length_ >= 1000.0
            ? fixed(length_ / 1000.0, 2) + " KM" : fixed(length_, 0) + " M";
        addText(b, font, layout.x + layout.w - 13.0f - textWidth(font, lengthText, 1.18f),
                layout.y + 10.0f, 1.18f, lengthText, panelWhite);
        // Compass label next to the cached arrow.
        addText(b, font, mapRight_ - 27.0f, mapTop_ + 5.0f, 1.0f, "N", muted);
        // Ghost path and marker.
        if (ghostAvailable && !ghost.samples.empty()) {
            const std::size_t step = std::max<std::size_t>(1, ghost.samples.size() / 220);
            std::pair<float, float> previous{};
            bool havePrevious = false;
            for (std::size_t i = 0; i < ghost.samples.size(); i += step) {
                const auto& sample = ghost.samples[i];
                const auto screen = worldToScreen(static_cast<float>(sample.x), static_cast<float>(sample.y));
                if (screen.first < mapLeft_ - 20.0f || screen.first > mapRight_ + 20.0f
                    || screen.second < mapTop_ - 20.0f || screen.second > mapBottom_ + 20.0f) {
                    havePrevious = false;
                } else {
                    if (havePrevious) addLine(b, previous.first, previous.second, screen.first, screen.second,
                                             1.25f, rgba(0.36f, 0.80f, 0.97f, 0.42f));
                    previous = screen;
                    havePrevious = true;
                }
            }
            if (lapTime <= ghost.lapTime + 1e-6 && lapTime >= ghost.samples.front().lapTime) {
                std::size_t index = 0;
                if (lapTime >= ghost.samples.back().lapTime) {
                    index = ghost.samples.size() - 1;
                } else {
                    const auto it = std::upper_bound(ghost.samples.begin(), ghost.samples.end(), lapTime,
                        [](double value, const GhostSample& sample) { return value < sample.lapTime; });
                    index = static_cast<std::size_t>(std::max<std::ptrdiff_t>(0, (it - ghost.samples.begin()) - 1));
                }
                const auto& a = ghost.samples[index];
                const auto& next = ghost.samples[std::min(index + 1, ghost.samples.size() - 1)];
                double fraction = 0.0;
                if (next.lapTime > a.lapTime + 1e-9)
                    fraction = std::clamp((lapTime - a.lapTime) / (next.lapTime - a.lapTime), 0.0, 1.0);
                double gx = a.x, gy = a.y, yaw = a.yaw;
                if (index + 1 < ghost.samples.size() && next.lapTime > a.lapTime + 1e-9) {
                    gx = a.x + fraction * (next.x - a.x);
                    gy = a.y + fraction * (next.y - a.y);
                    double yawDelta = next.yaw - a.yaw;
                    while (yawDelta > pi) yawDelta -= 2.0 * pi;
                    while (yawDelta < -pi) yawDelta += 2.0 * pi;
                    yaw += fraction * yawDelta;
                }
                const auto screen = worldToScreen(static_cast<float>(gx), static_cast<float>(gy));
                const float dx = static_cast<float>(std::cos(yaw));
                const float dy = -static_cast<float>(std::sin(yaw));
                drawChevron(b, screen.first, screen.second, dx, dy, 4.8f, rgba(0.015f, 0.025f, 0.035f, 0.78f));
                drawChevron(b, screen.first, screen.second, dx, dy, 3.4f, ghostColor);
            }
        }
        // Live car marker following vehicle yaw (screen +y is down; world y up).
        auto car = worldToScreen(carX, carY);
        car.first = std::clamp(car.first, mapLeft_ + 5.0f, mapRight_ - 5.0f);
        car.second = std::clamp(car.second, mapTop_ + 5.0f, mapBottom_ - 5.0f);
        const float dirX = static_cast<float>(std::cos(carYaw));
        const float dirY = -static_cast<float>(std::sin(carYaw));
        drawChevron(b, car.first, car.second, dirX, dirY, 8.2f, rgba(0.01f, 0.018f, 0.026f, 0.88f));
        drawChevron(b, car.first, car.second, dirX, dirY, 6.0f, amber);
        drawChevron(b, car.first, car.second, dirX, dirY, 2.4f, rgba(1.0f, 0.94f, 0.82f, 0.95f));
        (void)accent;
    }

private:
    struct PathPoint {
        float x{}, y{};
        float tangentX{1}, tangentY{};
        float curvature{};
        float s{};
    };

    std::pair<float, float> worldToScreen(float wx, float wy) const {
        return {mapCenterX_ + (wx - worldCenterX_) * scale_,
                mapCenterY_ - (wy - worldCenterY_) * scale_};
    }

    static void drawChevron(Builder& out, float x, float y, float dirX, float dirY, float size, Color color) {
        const float px = -dirY, py = dirX;
        mmTriangle(out, x + dirX * size, y + dirY * size,
                   x - dirX * size * 0.58f + px * size * 0.68f, y - dirY * size * 0.58f + py * size * 0.68f,
                   x - dirX * size * 0.22f, y - dirY * size * 0.22f, color);
        mmTriangle(out, x + dirX * size, y + dirY * size,
                   x - dirX * size * 0.22f, y - dirY * size * 0.22f,
                   x - dirX * size * 0.58f - px * size * 0.68f, y - dirY * size * 0.58f - py * size * 0.68f, color);
    }

    void rebuildCache(const MinimapPanelLayout& layout) {
        cachedX_ = layout.x; cachedY_ = layout.y; cachedW_ = layout.w; cachedH_ = layout.h;
        constexpr float headerHeight = 29.0f;
        mapLeft_ = layout.x + 9.0f;
        mapTop_ = layout.y + headerHeight;
        const float mapW = layout.w - 18.0f;
        const float mapH = layout.h - headerHeight - 10.0f;
        mapRight_ = mapLeft_ + mapW;
        mapBottom_ = mapTop_ + mapH;
        worldCenterX_ = 0.5f * (worldMinX_ + worldMaxX_);
        worldCenterY_ = 0.5f * (worldMinY_ + worldMaxY_);
        const float spanX = std::max(1e-3f, worldMaxX_ - worldMinX_);
        const float spanY = std::max(1e-3f, worldMaxY_ - worldMinY_);
        scale_ = std::min(mapW / spanX, mapH / spanY);
        mapCenterX_ = mapLeft_ + mapW * 0.5f;
        mapCenterY_ = mapTop_ + mapH * 0.5f;
        Builder cache;
        const Color accent{0.34f, 0.88f, 0.80f, 1.0f};
        const Color edge{0.22f, 0.33f, 0.41f, 0.92f};
        // Rounded dark-glass panel with border, shadow and header divider.
        mmRoundedRect(cache, layout.x - 4.0f, layout.y - 1.0f, layout.w + 8.0f, layout.h + 9.0f, 16.0f,
                      rgba(0.0f, 0.0f, 0.0f, 0.30f));
        mmRoundedRect(cache, layout.x, layout.y, layout.w, layout.h, 13.0f, edge);
        mmRoundedRect(cache, layout.x + 1.4f, layout.y + 1.4f, layout.w - 2.8f, layout.h - 2.8f, 11.8f,
                      rgba(0.016f, 0.026f, 0.038f, 0.90f));
        mmRoundedRect(cache, layout.x + 11.0f, layout.y + 8.0f, 3.0f, 13.0f, 1.5f, accent);
        addRect(cache, layout.x + 12.0f, layout.y + headerHeight - 2.0f, layout.w - 24.0f, 1.0f,
                rgba(0.22f, 0.33f, 0.41f, 0.38f));
        // Screen-space path and mitered normals.
        const int n = static_cast<int>(path_.size());
        std::vector<float> px(static_cast<std::size_t>(n)), py(static_cast<std::size_t>(n));
        std::vector<float> nx(static_cast<std::size_t>(n)), ny(static_cast<std::size_t>(n));
        std::vector<float> mx(static_cast<std::size_t>(n)), my(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const auto screen = worldToScreen(path_[static_cast<std::size_t>(i)].x, path_[static_cast<std::size_t>(i)].y);
            px[static_cast<std::size_t>(i)] = screen.first;
            py[static_cast<std::size_t>(i)] = screen.second;
        }
        for (int i = 0; i < n; ++i) {
            const int prev = (i + n - 1) % n, next = (i + 1) % n;
            const float dx = px[static_cast<std::size_t>(next)] - px[static_cast<std::size_t>(prev)];
            const float dy = py[static_cast<std::size_t>(next)] - py[static_cast<std::size_t>(prev)];
            const float len = std::max(1e-5f, std::hypot(dx, dy));
            const float tx = dx / len, ty = dy / len;
            nx[static_cast<std::size_t>(i)] = -ty;
            ny[static_cast<std::size_t>(i)] = tx;
            mx[static_cast<std::size_t>(i)] = -ty;
            my[static_cast<std::size_t>(i)] = tx;
        }
        for (int i = 0; i < n; ++i) {
            const int prev = (i + n - 1) % n;
            float sx = nx[static_cast<std::size_t>(prev)] + nx[static_cast<std::size_t>(i)];
            float sy = ny[static_cast<std::size_t>(prev)] + ny[static_cast<std::size_t>(i)];
            const float len = std::hypot(sx, sy);
            if (len < 1e-5f) continue;
            sx /= len; sy /= len;
            const float projection = std::max(0.35f, sx * nx[static_cast<std::size_t>(i)] + sy * ny[static_cast<std::size_t>(i)]);
            const float factor = std::min(2.4f, 1.0f / projection);
            mx[static_cast<std::size_t>(i)] = sx * factor;
            my[static_cast<std::size_t>(i)] = sy * factor;
        }
        auto emitRibbon = [&](float halfWidth, Color color, float widthAdd = 0.0f) {
            const float w = halfWidth + widthAdd;
            for (int i = 0; i < n; ++i) {
                const int j = (i + 1) % n;
                const std::size_t a = static_cast<std::size_t>(i), b = static_cast<std::size_t>(j);
                const float ax0 = px[a] + mx[a] * w, ay0 = py[a] + my[a] * w;
                const float ax1 = px[b] + mx[b] * w, ay1 = py[b] + my[b] * w;
                const float bx1 = px[b] - mx[b] * w, by1 = py[b] - my[b] * w;
                const float bx0 = px[a] - mx[a] * w, by0 = py[a] - my[a] * w;
                mmQuad(cache, ax0, ay0, ax1, ay1, bx1, by1, bx0, by0, color);
            }
        };
        const float halfWidthM = static_cast<float>(width_ * 0.5);
        const float halfPx = std::max(halfWidthM * scale_, 3.3f);
        // Soft outer glow.
        emitRibbon(halfPx, rgba(0.012f, 0.020f, 0.028f, 0.58f), 3.4f);
        // Red/white corner kerbs on curved sections outside the road edge.
        for (int i = 0; i < n; ++i) {
            const int j = (i + 1) % n;
            const std::size_t a = static_cast<std::size_t>(i), b = static_cast<std::size_t>(j);
            const float curvature = std::max(std::abs(path_[a].curvature), std::abs(path_[b].curvature));
            if (curvature < 0.0045f) continue;
            const bool red = ((i / 2) % 2) == 0;
            const Color kerb = red ? rgba(0.86f, 0.14f, 0.11f, 0.98f) : rgba(0.93f, 0.94f, 0.95f, 0.96f);
            const float inner = halfPx + 0.55f, outer = halfPx + 2.75f;
            for (float side : {1.0f, -1.0f}) {
                const float ax0 = px[a] + mx[a] * inner * side, ay0 = py[a] + my[a] * inner * side;
                const float ax1 = px[b] + mx[b] * inner * side, ay1 = py[b] + my[b] * inner * side;
                const float bx1 = px[b] + mx[b] * outer * side, by1 = py[b] + my[b] * outer * side;
                const float bx0 = px[a] + mx[a] * outer * side, by0 = py[a] + my[a] * outer * side;
                mmQuad(cache, ax0, ay0, ax1, ay1, bx1, by1, bx0, by0, kerb);
            }
        }
        // Layered outer border, asphalt fill and subtle highlight.
        emitRibbon(halfPx + 0.85f, rgba(0.62f, 0.74f, 0.82f, 0.96f));
        emitRibbon(halfPx, rgba(0.128f, 0.148f, 0.178f, 1.0f));
        emitRibbon(halfPx, rgba(0.205f, 0.232f, 0.270f, 0.62f), -(halfPx * 0.58f));
        // Start/finish checkered bar.
        {
            const std::size_t a = 0, next = 1;
            const std::size_t prev = static_cast<std::size_t>(n - 1);
            float tx = px[next] - px[prev];
            float ty = py[next] - py[prev];
            const float len = std::max(1e-5f, std::hypot(tx, ty));
            tx /= len; ty /= len;
            const float barNx = -ty, barNy = tx;
            const int cols = halfPx > 5.0f ? 8 : 4;
            const float halfAcross = halfPx + 0.55f;
            const float cellW = 2.0f * halfAcross / static_cast<float>(cols);
            const float barThickness = 3.0f;
            for (int row = 0; row < 2; ++row) {
                for (int col = 0; col < cols; ++col) {
                    const float along0 = -0.5f * barThickness + row * 0.5f * barThickness;
                    const float along1 = along0 + 0.5f * barThickness;
                    const float lat0 = -halfAcross + col * cellW;
                    const float lat1 = lat0 + cellW;
                    const Color color = ((row + col) % 2 == 0) ? rgba(0.95f, 0.96f, 0.97f, 1.0f)
                                                               : rgba(0.025f, 0.030f, 0.038f, 1.0f);
                    auto corner = [&](float along, float lat) {
                        return std::pair<float, float>{px[a] + tx * along + barNx * lat,
                                                       py[a] + ty * along + barNy * lat};
                    };
                    const auto p0 = corner(along0, lat0), p1 = corner(along0, lat1);
                    const auto p2 = corner(along1, lat1), p3 = corner(along1, lat0);
                    mmQuad(cache, p0.first, p0.second, p1.first, p1.second, p2.first, p2.second, p3.first, p3.second, color);
                }
            }
        }
        // Sector ticks at one third and two thirds of the lap.
        for (double fraction : {1.0 / 3.0, 2.0 / 3.0}) {
            const int index = static_cast<int>(std::llround(fraction * n)) % n;
            const std::size_t k = static_cast<std::size_t>(index);
            const float reach = halfPx + 2.8f;
            addLine(cache, px[k] + mx[k] * reach, py[k] + my[k] * reach,
                    px[k] - mx[k] * reach, py[k] - my[k] * reach, 1.35f,
                    rgba(0.34f, 0.88f, 0.80f, 0.78f));
        }
        // North/orientation compass in the map corner (world +y is up).
        const float compassX = mapRight_ - 13.0f, compassY = mapTop_ + 13.0f;
        addDisc(cache, compassX, compassY, 8.0f, rgba(0.035f, 0.060f, 0.080f, 0.86f), 18);
        addDisc(cache, compassX, compassY, 7.0f, rgba(0.075f, 0.110f, 0.140f, 0.90f), 18);
        mmTriangle(cache, compassX, compassY - 4.6f, compassX + 3.1f, compassY + 3.4f,
                   compassX, compassY + 1.6f, accent);
        mmTriangle(cache, compassX, compassY - 4.6f, compassX - 3.1f, compassY + 3.4f,
                   compassX, compassY + 1.6f, accent);
        cache_.swap(cache.vertices);
        ++revision_;
    }

    std::string label_, idName_;
    double length_{};
    double width_{14.0};
    std::vector<PathPoint> path_;
    std::vector<Vtx> cache_;
    float worldMinX_{}, worldMaxX_{}, worldMinY_{}, worldMaxY_{};
    float worldCenterX_{}, worldCenterY_{};
    float mapLeft_{}, mapTop_{}, mapRight_{}, mapBottom_{}, mapCenterX_{}, mapCenterY_{};
    float scale_{1.0f};
    float cachedX_{}, cachedY_{}, cachedW_{-1.0f}, cachedH_{-1.0f};
    std::uint64_t revision_{1};
};
