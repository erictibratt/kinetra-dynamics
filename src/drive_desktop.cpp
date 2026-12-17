#include "kinetra/config.hpp"
#include "kinetra/drive_session.hpp"
#include "win_audio.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace kinetra;
using namespace kinetra::desktop;
using Clock = std::chrono::steady_clock;

constexpr COLORREF background = RGB(13, 18, 26);
constexpr COLORREF panel = RGB(19, 27, 38);
constexpr COLORREF elevated = RGB(25, 36, 49);
constexpr COLORREF border = RGB(47, 64, 80);
constexpr COLORREF muted = RGB(143, 161, 182);
constexpr COLORREF white = RGB(236, 245, 251);
constexpr COLORREF accent = RGB(104, 231, 210);
constexpr COLORREF amber = RGB(247, 173, 104);
constexpr COLORREF blue = RGB(110, 170, 245);
constexpr COLORREF asphalt = RGB(52, 57, 66);
constexpr COLORREF grass = RGB(22, 40, 29);
constexpr COLORREF carPaint = RGB(181, 36, 46);
constexpr COLORREF carDark = RGB(28, 32, 40);

RECT rectangle(int x, int y, int w, int h) { return {x, y, x + w, y + h}; }

std::wstring fmt(double value, int decimals = 0) {
    std::wostringstream out;
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(decimals) << value;
    return out.str();
}

struct Painter {
    HDC dc;
    HFONT fontSmall{}, fontLabel{}, fontBig{}, fontHead{};
    explicit Painter(HDC target) : dc(target) {
        fontSmall = font(13, FW_NORMAL);
        fontLabel = font(15, FW_SEMIBOLD);
        fontBig = font(34, FW_SEMIBOLD);
        fontHead = font(21, FW_SEMIBOLD);
        SetBkMode(dc, TRANSPARENT);
    }
    ~Painter() { for (auto item : {fontSmall, fontLabel, fontBig, fontHead}) DeleteObject(item); }
    static HFONT font(int size, int weight) {
        return CreateFontW(-size, 0, 0, 0, weight, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                           OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                           DEFAULT_PITCH, L"Segoe UI");
    }
    void fill(RECT r, COLORREF color) {
        const auto brush = CreateSolidBrush(color);
        FillRect(dc, &r, brush);
        DeleteObject(brush);
    }
    void stroke(RECT r, COLORREF color) {
        const auto brush = CreateSolidBrush(color);
        FrameRect(dc, &r, brush);
        DeleteObject(brush);
    }
    void line(int x, int y, int x1, int y1, COLORREF color, int thickness = 1) {
        const auto pen = CreatePen(PS_SOLID, thickness, color);
        const auto old = SelectObject(dc, pen);
        MoveToEx(dc, x, y, nullptr);
        LineTo(dc, x1, y1);
        SelectObject(dc, old);
        DeleteObject(pen);
    }
    void str(RECT r, const std::wstring& value, COLORREF color, HFONT font, UINT mode = DT_LEFT) {
        const auto old = SelectObject(dc, font);
        SetTextColor(dc, color);
        SetBkMode(dc, TRANSPARENT);
        DrawTextW(dc, value.c_str(), static_cast<int>(value.size()), &r,
                  mode | DT_NOPREFIX | DT_SINGLELINE | DT_VCENTER | DT_END_ELLIPSIS);
        SelectObject(dc, old);
    }
};

struct Options {
    std::filesystem::path config, log, capture, ir;
    double seconds{};
    unsigned threads{};
    bool autopilot{};
    bool cuda{};
    ExhaustSource source{ExhaustSource::runner};
};

struct SharedInput {
    std::mutex mutex;
    double throttle{}, brake{}, steer{}, handbrake{};
    bool shiftUp{}, shiftDown{}, reset{};
};

struct SharedOutput {
    std::mutex mutex;
    DriveTelemetry telemetry;
    VehicleState vehicle;
    Track::Projection projection;
    EngineState engine;
    double throughput{};
    double audioSeconds{};
    std::string error;
    bool ready{};
};

struct Worker {
    explicit Worker(const Options& options, AudioQueue& audio, std::shared_ptr<SharedInput> input,
                    std::shared_ptr<SharedOutput> output)
        : options_(options), audio_(audio), input_(std::move(input)), output_(std::move(output)) {
        thread_ = std::jthread([this](std::stop_token stop) { run(stop); });
    }
    ~Worker() {
        thread_.request_stop();
        if (thread_.joinable()) thread_.join();
    }

private:
    void run(std::stop_token stop) {
        try {
            auto config = loadConfig(options_.config);
            DriveOptions driveOptions;
            driveOptions.threads = options_.threads;
            driveOptions.cuda = options_.cuda;
            DriveSession session(std::move(config), {}, {}, defaultTrackConfig(), driveOptions);
            Acoustics mixer(deviceRate, 1.65, 0, session.engine().config().intakeBranches() == 2);
            mixer.setExhaustSource(options_.source);
            if (!options_.ir.empty()) mixer.loadImpulseResponse(options_.ir);
            const auto begin = Clock::now();
            const double simulatedStart = session.time();
            // Keep a small simulation lead so the audio ring buffers scheduling jitter.
            constexpr double lead = 0.12;
            auto lastPublish = begin;
            while (!stop.stop_requested()) {
                DriverInput input;
                {
                    std::lock_guard lock(input_->mutex);
                    input.throttle = input_->throttle;
                    input.brake = input_->brake;
                    input.steer = input_->steer;
                    input.handbrake = input_->handbrake;
                    input.shiftUp = input_->shiftUp;
                    input.shiftDown = input_->shiftDown;
                    input.reset = input_->reset;
                    input_->shiftUp = input_->shiftDown = input_->reset = false;
                }
                if (options_.autopilot) input = autopilotInput(session);
                const auto now = Clock::now();
                const double elapsed = std::chrono::duration<double>(now - begin).count();
                const double targetTime = simulatedStart + elapsed + lead;
                if (session.time() < targetTime - 1e-9) {
                    const double chunk = std::min(targetTime - session.time(), 0.006);
                    session.advance(input, chunk, [&](const EngineState& state) {
                        const auto frames = mixer.update(state);
                        for (int i = 0; i < frames.count; ++i) {
                            if (audio_.size() < 16384) audio_.push(frames.values[i]);
                        }
                    });
                }
                const double publishInterval = std::chrono::duration<double>(now - lastPublish).count();
                if (publishInterval >= 0.012) {
                    lastPublish = now;
                    std::lock_guard lock(output_->mutex);
                    output_->telemetry = session.telemetry();
                    output_->vehicle = session.vehicleState();
                    output_->projection = session.projection();
                    output_->engine = session.engineState();
                    output_->throughput = elapsed > 0.05
                        ? std::clamp((session.time() - simulatedStart - lead) / elapsed, 0.0, 4.0)
                        : 1.0;
                    output_->ready = true;
                }
                if (session.time() >= targetTime - 1e-9) {
                    std::unique_lock lock(input_->mutex);
                    // Sleep without blocking input: a short wait is adequate for 60 Hz control.
                    lock.unlock();
                    Sleep(1);
                }
            }
        } catch (const std::exception& cause) {
            std::lock_guard lock(output_->mutex);
            output_->error = cause.what();
        }
    }

    Options options_;
    AudioQueue& audio_;
    std::shared_ptr<SharedInput> input_;
    std::shared_ptr<SharedOutput> output_;
    std::jthread thread_;
};

POINT screenPoint(double wx, double wy, double camX, double camY, double scale,
                  int left, int top, int width, int height) {
    return {left + static_cast<long>(width * 0.5 + (wx - camX) * scale),
            top + static_cast<long>(height * 0.5 - (wy - camY) * scale)};
}

bool savePngOrBmp(HWND window, const std::filesystem::path& path) {
    RECT rect{};
    GetClientRect(window, &rect);
    const int width = rect.right - rect.left;
    const int height = rect.bottom - rect.top;
    if (width < 1 || height < 1) return false;
    const HDC dc = GetDC(window);
    const HDC memory = CreateCompatibleDC(dc);
    const HBITMAP bitmap = CreateCompatibleBitmap(dc, width, height);
    const HBITMAP old = static_cast<HBITMAP>(SelectObject(memory, bitmap));
    BitBlt(memory, 0, 0, width, height, dc, 0, 0, SRCCOPY);
    SelectObject(memory, old);
    DeleteDC(memory);
    ReleaseDC(window, dc);

    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth = width;
    info.bmiHeader.biHeight = height;
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 24;
    info.bmiHeader.biCompression = BI_RGB;
    const int stride = (width * 3 + 3) & ~3;
    std::vector<unsigned char> pixels(static_cast<std::size_t>(stride) * height);
    HDC screen = GetDC(nullptr);
    GetDIBits(screen, bitmap, 0, static_cast<UINT>(height), pixels.data(), &info, DIB_RGB_COLORS);
    ReleaseDC(nullptr, screen);
    DeleteObject(bitmap);

    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    const std::uint32_t imageSize = static_cast<std::uint32_t>(stride) * height;
    const std::uint32_t fileSize = 54 + imageSize;
    auto u16 = [&](std::uint16_t v) { out.put(static_cast<char>(v & 255)); out.put(static_cast<char>((v >> 8) & 255)); };
    auto u32 = [&](std::uint32_t v) {
        out.put(static_cast<char>(v & 255)); out.put(static_cast<char>((v >> 8) & 255));
        out.put(static_cast<char>((v >> 16) & 255)); out.put(static_cast<char>((v >> 24) & 255));
    };
    out.put('B'); out.put('M'); u32(fileSize); u16(0); u16(0); u32(54);
    u32(40); u32(static_cast<std::uint32_t>(width)); u32(static_cast<std::uint32_t>(height));
    u16(1); u16(24); u32(0); u32(imageSize); u32(2835); u32(2835); u32(0); u32(0);
    out.write(reinterpret_cast<const char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
    return static_cast<bool>(out);
}

class DriveApplication {
public:
    explicit DriveApplication(Options options) : options_(std::move(options)) {}
    int run(HINSTANCE instance, int show) {
        windowClass_.cbSize = sizeof(windowClass_);
        windowClass_.hInstance = instance;
        windowClass_.lpfnWndProc = windowProc;
        windowClass_.lpszClassName = L"KinetraDrive";
        windowClass_.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        windowClass_.hbrBackground = nullptr;
        if (!RegisterClassExW(&windowClass_)) throw std::runtime_error("could not register drive window class");
        window_ = CreateWindowExW(0, windowClass_.lpszClassName, L"Kinetra Dynamics | Drive",
                                  WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN, CW_USEDEFAULT, CW_USEDEFAULT,
                                  1450, 930, nullptr, nullptr, instance, this);
        if (!window_) throw std::runtime_error("could not create drive window");
        if (options_.config.empty()) {
            std::array<wchar_t, 32768> executable{};
            const auto count = GetModuleFileNameW(nullptr, executable.data(), static_cast<DWORD>(executable.size()));
            options_.config = defaultConfigPath(std::wstring_view(executable.data(), count));
        }
        if (options_.threads == 0) options_.threads = defaultWorkerCount();
        trackConfig_ = defaultTrackConfig();
        Track track(trackConfig_);
        trackLength_ = track.length();
        track_ = std::make_unique<Track>(track);
        Share input = std::make_shared<SharedInput>();
        output_ = std::make_shared<SharedOutput>();
        input_ = input;
        audio_ = std::make_unique<AudioQueue>();
        worker_ = std::make_unique<Worker>(options_, *audio_, input_, output_);
        // Prime the ring before starting playback so launch latency does not
        // register as an audio underrun.
        const auto primeDeadline = Clock::now() + std::chrono::milliseconds(1500);
        while (audio_->size() < idleRingFrames && Clock::now() < primeDeadline) {
            bool failed{};
            {
                std::lock_guard lock(output_->mutex);
                failed = !output_->error.empty();
            }
            if (failed) break;
            Sleep(2);
        }
        started_ = Clock::now();
        try {
            player_ = std::make_unique<WavePlayer>(*audio_, 0, 256);
        } catch (...) {
            player_.reset();
        }
        ShowWindow(window_, options_.capture.empty() ? show : SW_SHOWNOACTIVATE);
        UpdateWindow(window_);
        layout();
        if (!SetTimer(window_, 1, 15, nullptr)) throw std::runtime_error("could not start drive timer");
        MSG message{};
        while (GetMessageW(&message, nullptr, 0, 0) > 0) {
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
        return static_cast<int>(message.wParam);
    }

    LRESULT dispatch(HWND window, UINT message, WPARAM wp, LPARAM lp) {
        switch (message) {
        case WM_NCCREATE: {
            const auto* params = reinterpret_cast<CREATESTRUCT*>(lp);
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(params->lpCreateParams));
            return TRUE;
        }
        case WM_SIZE:
            layout();
            return 0;
        case WM_GETMINMAXINFO: {
            auto* info = reinterpret_cast<MINMAXINFO*>(lp);
            info->ptMinTrackSize = {1100, 720};
            return 0;
        }
        case WM_ERASEBKGND: return 1;
        case WM_TIMER:
            tick();
            return 0;
        case WM_PAINT:
            paint();
            return 0;
        case WM_KEYDOWN:
            keyDown(static_cast<int>(wp), !(lp & (1L << 30)));
            return 0;
        case WM_KEYUP:
            keyUp(static_cast<int>(wp));
            return 0;
        case WM_KILLFOCUS:
            for (auto& key : keys_) key = false;
            syncKeys(false);
            return 0;
        case WM_MOUSEWHEEL:
            zoom_ = std::clamp(zoom_ * (GET_WHEEL_DELTA_WPARAM(wp) > 0 ? 1.12 : 1.0 / 1.12), 2.0, 14.0);
            InvalidateRect(window_, nullptr, FALSE);
            return 0;
        case WM_CLOSE:
            finish();
            return 0;
        case WM_DESTROY:
            KillTimer(window_, 1);
            PostQuitMessage(0);
            return 0;
        default:
            return DefWindowProcW(window, message, wp, lp);
        }
    }

private:
    using Share = std::shared_ptr<SharedInput>;

    static LRESULT CALLBACK windowProc(HWND window, UINT message, WPARAM wp, LPARAM lp) {
        if (message == WM_NCCREATE) {
            const auto* params = reinterpret_cast<CREATESTRUCT*>(lp);
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(params->lpCreateParams));
        }
        const auto app = reinterpret_cast<DriveApplication*>(GetWindowLongPtrW(window, GWLP_USERDATA));
        if (message == WM_NCCREATE) return TRUE;
        return app ? app->dispatch(window, message, wp, lp) : DefWindowProcW(window, message, wp, lp);
    }

    void layout() {
        if (!window_) return;
        RECT rect{};
        GetClientRect(window_, &rect);
        width_ = rect.right;
        height_ = rect.bottom;
        forcePaint_ = true;
    }

    void keyDown(int key, bool first) {
        if (key < 0 || key >= static_cast<int>(keys_.size())) return;
        keys_[static_cast<std::size_t>(key)] = true;
        if (first) {
            std::lock_guard lock(input_->mutex);
            if (key == 'E' || key == VK_SHIFT || key == VK_LSHIFT || key == VK_RSHIFT) input_->shiftUp = true;
            if (key == 'Q' || key == VK_CONTROL || key == VK_LCONTROL || key == VK_RCONTROL) input_->shiftDown = true;
            if (key == 'R') input_->reset = true;
            if (key == VK_ESCAPE) PostMessageW(window_, WM_CLOSE, 0, 0);
        }
        syncKeys(true);
    }

    void keyUp(int key) {
        if (key >= 0 && key < static_cast<int>(keys_.size())) keys_[static_cast<std::size_t>(key)] = false;
        syncKeys(true);
    }

    bool keyPressed(std::initializer_list<int> codes) const {
        for (int code : codes)
            if (code >= 0 && code < static_cast<int>(keys_.size()) && keys_[static_cast<std::size_t>(code)]) return true;
        return false;
    }

    void syncKeys(bool) {
        if (!input_) return;
        std::lock_guard lock(input_->mutex);
        input_->throttle = keyPressed({'W', VK_UP}) ? 1.0 : 0.0;
        input_->brake = keyPressed({'S', VK_DOWN}) ? 1.0 : 0.0;
        input_->steer = (keyPressed({'A', VK_LEFT}) ? -1.0 : 0.0) + (keyPressed({'D', VK_RIGHT}) ? 1.0 : 0.0);
        input_->handbrake = keyPressed({VK_SPACE}) ? 1.0 : 0.0;
    }

    void tick() {
        ++frameCount_;
        if (options_.seconds > 0 && !finished_) {
            const double elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
            if (elapsed >= options_.seconds) {
                finish();
                return;
            }
        }
        {
            std::lock_guard lock(output_->mutex);
            if (!output_->error.empty()) {
                error_.assign(output_->error.begin(), output_->error.end());
                if (!finished_) {
                    finished_ = true;
                    writeLog();
                    if (!options_.capture.empty()) savePngOrBmp(window_, options_.capture);
                    KillTimer(window_, 1);
                    PostQuitMessage(1);
                    return;
                }
            } else if (output_->ready) {
                telemetry_ = output_->telemetry;
                vehicle_ = output_->vehicle;
                projection_ = output_->projection;
                engine_ = output_->engine;
                throughput_ = output_->throughput;
            }
        }
        if (forcePaint_ || ++paintCounter_ >= 2) {
            paintCounter_ = 0;
            forcePaint_ = false;
            InvalidateRect(window_, nullptr, FALSE);
        }
    }

    void finish() {
        if (finished_) {
            DestroyWindow(window_);
            return;
        }
        finished_ = true;
        if (!options_.capture.empty()) {
            InvalidateRect(window_, nullptr, TRUE);
            UpdateWindow(window_);
            savePngOrBmp(window_, options_.capture);
        }
        writeLog();
        worker_.reset();
        player_.reset();
        audio_.reset();
        KillTimer(window_, 1);
        DestroyWindow(window_);
    }

    void writeLog() {
        if (options_.log.empty()) return;
        std::ofstream out(options_.log);
        if (!out) return;
        out << std::setprecision(9)
            << "scenario=drive autopilot=" << (options_.autopilot ? 1 : 0)
            << "\nthreads=" << options_.threads
            << "\nsimulated_s=" << telemetry_.time
            << "\nspeed_kmh=" << telemetry_.speedKmh
            << "\nrpm=" << telemetry_.rpm
            << "\ngear=" << telemetry_.gear
            << "\nclutch=" << telemetry_.clutch
            << "\nthrottle=" << telemetry_.throttle
            << "\nbrake=" << telemetry_.brake
            << "\nsteer=" << telemetry_.steer
            << "\ntrack_s=" << projection_.s
            << "\nlateral_m=" << projection_.lateral
            << "\noff_track=" << (telemetry_.offTrack ? 1 : 0)
            << "\nlaps=" << telemetry_.laps
            << "\nlap_time_s=" << telemetry_.lapTime
            << "\nbest_lap_s=" << telemetry_.bestLapTime
            << "\nlast_lap_s=" << telemetry_.lastLapTime
            << "\nphysics_factor=" << throughput_
            << "\naudio_latency_ms=" << (player_ ? player_->latencyMs() : -1)
            << "\naudio_underrun_blocks=" << (player_ ? player_->underruns() : 0)
            << "\naudio_device_queue_drains=" << (player_ ? player_->queueDrains() : 0)
            << "\nerror=";
        for (wchar_t c : error_) out.put(static_cast<char>(c));
        out << '\n';
    }

    void drawTrack(Painter& p, HDC dc, int left, int top, int width, int height) {
        RECT viewport{left, top, left + width, top + height};
        const int saved = SaveDC(dc);
        IntersectClipRect(dc, left, top, left + width, top + height);
        RECT all{left, top, left + width, top + height};
        p.fill(all, grass);
        const double camX = vehicle_.x;
        const double camY = vehicle_.y;
        const double halfWidth = trackConfig_.width * 0.5;
        const double step = 4.0;
        const int count = std::max(8, static_cast<int>(trackLength_ / step));
        std::vector<POINT> leftEdge, rightEdge;
        leftEdge.reserve(static_cast<std::size_t>(count) + 1);
        rightEdge.reserve(static_cast<std::size_t>(count) + 1);
        for (int i = 0; i <= count; ++i) {
            const double s = trackLength_ * i / count;
            const auto sample = track_->sample(s);
            const double nx = -sample.tangentY;
            const double ny = sample.tangentX;
            leftEdge.push_back(screenPoint(sample.x + nx * halfWidth, sample.y + ny * halfWidth,
                                           camX, camY, zoom_, left, top, width, height));
            rightEdge.push_back(screenPoint(sample.x - nx * halfWidth, sample.y - ny * halfWidth,
                                            camX, camY, zoom_, left, top, width, height));
        }
        std::vector<POINT> polygon;
        polygon.reserve(leftEdge.size() + rightEdge.size());
        polygon.insert(polygon.end(), leftEdge.begin(), leftEdge.end());
        polygon.insert(polygon.end(), rightEdge.rbegin(), rightEdge.rend());
        const auto brush = CreateSolidBrush(asphalt);
        const auto oldBrush = SelectObject(dc, brush);
        const auto oldPen = SelectObject(dc, GetStockObject(NULL_PEN));
        Polygon(dc, polygon.data(), static_cast<int>(polygon.size()));
        SelectObject(dc, oldPen);
        SelectObject(dc, oldBrush);
        DeleteObject(brush);
        const auto edgePen = CreatePen(PS_SOLID, 2, RGB(203, 210, 217));
        const auto old = SelectObject(dc, edgePen);
        Polyline(dc, leftEdge.data(), static_cast<int>(leftEdge.size()));
        Polyline(dc, rightEdge.data(), static_cast<int>(rightEdge.size()));
        SelectObject(dc, old);
        DeleteObject(edgePen);
        // Start/finish line.
        const auto start = track_->sample(0);
        const double nx = -start.tangentY, ny = start.tangentX;
        const double tx = start.tangentX, ty = start.tangentY;
        const double length = 1.6;
        std::array<POINT, 4> line{{
            screenPoint(start.x + nx * halfWidth - tx * length * 0.5, start.y + ny * halfWidth - ty * length * 0.5, camX, camY, zoom_, left, top, width, height),
            screenPoint(start.x + nx * halfWidth + tx * length * 0.5, start.y + ny * halfWidth + ty * length * 0.5, camX, camY, zoom_, left, top, width, height),
            screenPoint(start.x - nx * halfWidth + tx * length * 0.5, start.y - ny * halfWidth + ty * length * 0.5, camX, camY, zoom_, left, top, width, height),
            screenPoint(start.x - nx * halfWidth - tx * length * 0.5, start.y - ny * halfWidth - ty * length * 0.5, camX, camY, zoom_, left, top, width, height),
        }};
        const auto lineBrush = CreateSolidBrush(RGB(235, 238, 240));
        const auto lineOld = SelectObject(dc, lineBrush);
        Polygon(dc, line.data(), 4);
        SelectObject(dc, lineOld);
        DeleteObject(lineBrush);
        RestoreDC(dc, saved);
    }

    void drawCar(Painter& p, HDC dc, int left, int top, int width, int height) {
        const int saved = SaveDC(dc);
        IntersectClipRect(dc, left, top, left + width, top + height);
        const auto localPoint = [&](double lx, double ly) {
            const double c = std::cos(vehicle_.yaw), s = std::sin(vehicle_.yaw);
            return screenPoint(vehicle_.x + c * lx - s * ly, vehicle_.y + s * lx + c * ly,
                               vehicle_.x, vehicle_.y, zoom_, left, top, width, height);
        };
        const auto config = VehicleConfig{};
        const double front = config.cgToFront + 0.82;
        const double rear = -(config.cgToRear + 0.78);
        const double halfBody = 0.94;
        std::array<POINT, 4> shadow{{
            localPoint(front, halfBody + 0.10), localPoint(front, -halfBody - 0.10),
            localPoint(rear, -halfBody - 0.10), localPoint(rear, halfBody + 0.10),
        }};
        const auto shadowBrush = CreateSolidBrush(RGB(12, 22, 17));
        const auto old = SelectObject(dc, shadowBrush);
        Polygon(dc, shadow.data(), 4);
        SelectObject(dc, old);
        DeleteObject(shadowBrush);
        // Wheels.
        auto wheel = [&](double lx, double ly, double steer) {
            const double c = std::cos(steer), s = std::sin(steer);
            std::array<POINT, 4> points{{
                localPoint(lx + c * 0.34 - s * 0.13, ly + s * 0.34 + c * 0.13),
                localPoint(lx + c * 0.34 + s * 0.13, ly + s * 0.34 - c * 0.13),
                localPoint(lx - c * 0.34 + s * 0.13, ly - s * 0.34 - c * 0.13),
                localPoint(lx - c * 0.34 - s * 0.13, ly - s * 0.34 + c * 0.13),
            }};
            const auto brush = CreateSolidBrush(RGB(15, 17, 22));
            const auto oldWheel = SelectObject(dc, brush);
            Polygon(dc, points.data(), 4);
            SelectObject(dc, oldWheel);
            DeleteObject(brush);
        };
        const double wheelY = config.trackWidth * 0.5 - 0.04;
        wheel(config.cgToFront, wheelY, vehicle_.steerAngle);
        wheel(config.cgToFront, -wheelY, vehicle_.steerAngle);
        wheel(-config.cgToRear, wheelY, 0.0);
        wheel(-config.cgToRear, -wheelY, 0.0);
        std::array<POINT, 4> body{{
            localPoint(front, halfBody), localPoint(front, -halfBody),
            localPoint(rear, -halfBody), localPoint(rear, halfBody),
        }};
        const auto paint = CreateSolidBrush(carPaint);
        const auto oldPaint = SelectObject(dc, paint);
        const auto outline = CreatePen(PS_SOLID, 2, RGB(90, 16, 22));
        const auto oldOutline = SelectObject(dc, outline);
        Polygon(dc, body.data(), 4);
        SelectObject(dc, oldOutline);
        DeleteObject(outline);
        SelectObject(dc, oldPaint);
        DeleteObject(paint);
        std::array<POINT, 4> glass{{
            localPoint(0.62, halfBody * 0.72), localPoint(0.62, -halfBody * 0.72),
            localPoint(-0.18, -halfBody * 0.72), localPoint(-0.18, halfBody * 0.72),
        }};
        const auto glassBrush = CreateSolidBrush(RGB(34, 54, 68));
        const auto oldGlass = SelectObject(dc, glassBrush);
        Polygon(dc, glass.data(), 4);
        SelectObject(dc, oldGlass);
        DeleteObject(glassBrush);
        if (telemetry_.brake > 0.05) {
            const auto brakeBrush = CreateSolidBrush(RGB(255, 70, 70));
            const auto oldBrake = SelectObject(dc, brakeBrush);
            for (double side : {-0.58, 0.58}) {
                std::array<POINT, 4> lamp{{
                    localPoint(rear - 0.02, side + 0.18), localPoint(rear - 0.02, side - 0.18),
                    localPoint(rear + 0.14, side - 0.18), localPoint(rear + 0.14, side + 0.18),
                }};
                Polygon(dc, lamp.data(), 4);
            }
            SelectObject(dc, oldBrake);
            DeleteObject(brakeBrush);
        }
        RestoreDC(dc, saved);
    }

    void paintCanvas(HDC dc, int width, int height) {
        Painter p(dc);
        p.fill(rectangle(0, 0, width, height), background);
        const int sidebar = 326;
        const int viewW = std::max(1, width - sidebar);
        viewWidth_ = viewW;
        viewHeight_ = height;
        // Simple top-down view of the car and track, centred on the vehicle.
        drawTrack(p, dc, 0, 0, viewW, height);
        drawCar(p, dc, 0, 0, viewW, height);

        const int sx = viewW;
        p.fill(rectangle(sx, 0, sidebar, height), panel);
        p.fill(rectangle(sx, 0, 1, height), border);
        p.str(rectangle(sx + 18, 16, 280, 28), L"KINETRA DRIVE", white, p.fontHead);
        p.str(rectangle(sx + 18, 45, 280, 18), L"KINETRA HANDLING LOOP", accent, p.fontSmall);
        p.str(rectangle(sx + 18, 78, 180, 54), fmt(telemetry_.speedKmh, 1), white, p.fontBig);
        p.str(rectangle(sx + 196, 95, 110, 22), L"km/h", muted, p.fontLabel);
        p.str(rectangle(sx + 18, 138, 120, 20), L"GEAR", muted, p.fontSmall);
        p.str(rectangle(sx + 18, 158, 140, 34), telemetry_.gear > 0 ? std::to_wstring(telemetry_.gear)
              : telemetry_.gear == 0 ? L"N" : L"R", white, p.fontLabel);
        p.str(rectangle(sx + 180, 138, 120, 20), L"RPM", muted, p.fontSmall);
        p.str(rectangle(sx + 180, 158, 130, 34), fmt(telemetry_.rpm), white, p.fontLabel, DT_RIGHT);
        if (telemetry_.shifting) p.str(rectangle(sx + 90, 158, 90, 34), L"SHIFT", amber, p.fontSmall, DT_CENTER);
        const int rpmBarWidth = static_cast<int>((sidebar - 36) * std::clamp(telemetry_.rpm / 8500.0, 0.0, 1.0));
        p.fill(rectangle(sx + 18, 205, sidebar - 36, 8), border);
        p.fill(rectangle(sx + 18, 205, rpmBarWidth, 8), telemetry_.rpm > 7200 ? amber : accent);

        p.str(rectangle(sx + 18, 232, 100, 18), L"THROTTLE", muted, p.fontSmall);
        p.fill(rectangle(sx + 118, 236, sidebar - 136, 8), border);
        p.fill(rectangle(sx + 118, 236, static_cast<int>((sidebar - 136) * std::clamp(telemetry_.throttle, 0.0, 1.0)), 8), accent);
        p.str(rectangle(sx + 18, 260, 100, 18), L"BRAKE", muted, p.fontSmall);
        p.fill(rectangle(sx + 118, 264, sidebar - 136, 8), border);
        p.fill(rectangle(sx + 118, 264, static_cast<int>((sidebar - 136) * std::clamp(telemetry_.brake, 0.0, 1.0)), 8), amber);
        p.str(rectangle(sx + 18, 288, 100, 18), L"CLUTCH", muted, p.fontSmall);
        p.fill(rectangle(sx + 118, 292, sidebar - 136, 8), border);
        p.fill(rectangle(sx + 118, 292, static_cast<int>((sidebar - 136) * std::clamp(telemetry_.clutch, 0.0, 1.0)), 8), blue);
        p.str(rectangle(sx + 18, 318, 130, 18), L"STEER", muted, p.fontSmall);
        p.fill(rectangle(sx + 148, 322, sidebar - 166, 8), border);
        const int center = sx + 148 + (sidebar - 166) / 2;
        const int offset = static_cast<int>((sidebar - 166) * 0.5 * std::clamp(telemetry_.steer, -1.0, 1.0));
        p.fill(rectangle(std::min(center, center + offset), 320, std::abs(offset) + 3, 12), blue);

        p.line(sx + 18, 350, sx + sidebar - 18, 350, border);
        p.str(rectangle(sx + 18, 364, 140, 20), L"LAP", white, p.fontLabel);
        p.str(rectangle(sx + 180, 364, 120, 20), std::to_wstring(telemetry_.laps), white, p.fontLabel, DT_RIGHT);
        p.str(rectangle(sx + 18, 392, 140, 20), L"CURRENT", muted, p.fontSmall);
        p.str(rectangle(sx + 180, 392, 120, 20), fmt(telemetry_.lapTime, 2) + L" s", white, p.fontLabel, DT_RIGHT);
        p.str(rectangle(sx + 18, 418, 140, 20), L"BEST", muted, p.fontSmall);
        p.str(rectangle(sx + 170, 418, 130, 20), telemetry_.bestLapTime > 0 ? fmt(telemetry_.bestLapTime, 2) + L" s" : L"--", accent, p.fontLabel, DT_RIGHT);
        p.str(rectangle(sx + 18, 444, 140, 20), L"LAST", muted, p.fontSmall);
        p.str(rectangle(sx + 170, 444, 130, 20), telemetry_.lastLapTime > 0 ? fmt(telemetry_.lastLapTime, 2) + L" s" : L"--", white, p.fontLabel, DT_RIGHT);

        p.line(sx + 18, 478, sx + sidebar - 18, 478, border);
        p.str(rectangle(sx + 18, 492, 280, 20), telemetry_.offTrack ? L"OFF TRACK - LOW GRIP" : L"TRACK LIMITS OK",
              telemetry_.offTrack ? amber : accent, p.fontSmall);
        if (telemetry_.wrongWay) p.str(rectangle(sx + 18, 514, 280, 20), L"WRONG WAY", amber, p.fontLabel);
        if (telemetry_.stalled) p.str(rectangle(sx + 18, 536, 280, 20), L"STALLED - PRESS R", amber, p.fontLabel);
        else if (!telemetry_.engineRunning) p.str(rectangle(sx + 18, 536, 280, 20), L"STARTING ENGINE", muted, p.fontSmall);
        p.str(rectangle(sx + 18, 564, 290, 20), L"W/S throttle/brake  A/D steer", muted, p.fontSmall);
        p.str(rectangle(sx + 18, 586, 290, 20), L"E/Q shift  Space handbrake", muted, p.fontSmall);
        p.str(rectangle(sx + 18, 608, 290, 20), L"R reset  Esc quit  Wheel zoom", muted, p.fontSmall);
        if (telemetry_.engineRunning)
            p.str(rectangle(sx + 18, 636, 280, 20), L"ENGINE RUNNING", accent, p.fontSmall);

        const double elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
        const double fps = elapsed > 0.2 ? frameCount_ / elapsed : 0.0;
        p.str(rectangle(sx + 18, height - 82, 280, 18), L"FPS " + fmt(fps, 0) + L"   PHYS " + fmt(throughput_, 2) + L"x", muted, p.fontSmall);
        p.str(rectangle(sx + 18, height - 62, 280, 18),
              player_ ? L"AUDIO QUEUE " + fmt(player_->latencyMs(), 1) + L" ms  /  " + std::to_wstring(player_->underruns()) + L" starved"
                      : L"AUDIO DEVICE UNAVAILABLE", muted, p.fontSmall);
        p.str(rectangle(sx + 18, height - 42, 280, 18), L"ZOOM " + fmt(zoom_, 1) + L" px/m", muted, p.fontSmall);
        if (!error_.empty()) p.str(rectangle(sx + 18, height - 128, 280, 18), error_, amber, p.fontSmall);
    }

    void paint() {
        PAINTSTRUCT region{};
        const HDC target = BeginPaint(window_, &region);
        if (width_ < 2 || height_ < 2) {
            EndPaint(window_, &region);
            return;
        }
        const HDC memory = CreateCompatibleDC(target);
        const HBITMAP bitmap = CreateCompatibleBitmap(target, width_, height_);
        const auto old = SelectObject(memory, bitmap);
        paintCanvas(memory, width_, height_);
        BitBlt(target, 0, 0, width_, height_, memory, 0, 0, SRCCOPY);
        SelectObject(memory, old);
        DeleteObject(bitmap);
        DeleteDC(memory);
        EndPaint(window_, &region);
    }

    Options options_;
    WNDCLASSEXW windowClass_{};
    HWND window_{};
    int width_{}, height_{}, viewWidth_{}, viewHeight_{}, paintCounter_{}, frameCount_{};
    double zoom_{5.0};
    bool forcePaint_{true}, finished_{};
    Clock::time_point started_;
    TrackConfig trackConfig_;
    std::unique_ptr<Track> track_;
    double trackLength_{};
    std::shared_ptr<SharedInput> input_;
    std::shared_ptr<SharedOutput> output_;
    std::unique_ptr<AudioQueue> audio_;
    std::unique_ptr<WavePlayer> player_;
    std::unique_ptr<Worker> worker_;
    DriveTelemetry telemetry_;
    VehicleState vehicle_;
    Track::Projection projection_;
    EngineState engine_;
    double throughput_{};
    std::array<bool, 256> keys_{};
    std::wstring error_;
};

} // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, LPWSTR, int show) {
    Options options;
    int argc{};
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!argv) return 1;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::wstring option = argv[i];
            if (option == L"--autopilot") { options.autopilot = true; continue; }
            if (option == L"--cuda") { options.cuda = true; continue; }
            if (i + 1 >= argc) throw std::invalid_argument("missing command-line option value");
            if (option == L"--config") options.config = argv[++i];
            else if (option == L"--log") options.log = argv[++i];
            else if (option == L"--capture") options.capture = argv[++i];
            else if (option == L"--ir") options.ir = argv[++i];
            else if (option == L"--seconds") options.seconds = std::clamp(std::stod(argv[++i]), 0.5, 600.0);
            else if (option == L"--threads") {
                options.threads = static_cast<unsigned>(std::stoi(argv[++i]));
                if (options.threads < 1 || options.threads > 12) throw std::invalid_argument("expected 1 to 12 workers");
            } else if (option == L"--source") {
                const std::wstring source = argv[++i];
                if (source == L"runner") options.source = ExhaustSource::runner;
                else if (source == L"tailpipe") options.source = ExhaustSource::tailpipe;
                else throw std::invalid_argument("expected runner or tailpipe exhaust source");
            } else throw std::invalid_argument("unknown command-line option");
        }
        LocalFree(argv);
        argv = nullptr;
        SetProcessDPIAware();
        DriveApplication app(std::move(options));
        return app.run(instance, show);
    } catch (const std::exception& cause) {
        if (argv) LocalFree(argv);
        if (!options.log.empty()) { std::ofstream out(options.log); out << cause.what() << '\n'; }
        if (options.capture.empty()) MessageBoxA(nullptr, cause.what(), "Kinetra Drive", MB_ICONERROR | MB_OK);
        return 1;
    }
}
