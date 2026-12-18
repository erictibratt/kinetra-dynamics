#include "desktop_runtime.hpp"
#include "kinetra/config.hpp"

#include <commdlg.h>
#include <shellapi.h>
#include <windowsx.h>

#include <algorithm>
#include <complex>
#include <cwchar>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace kinetra::desktop {
namespace {

using Clock=std::chrono::steady_clock;
constexpr COLORREF background=RGB(13,18,26), panel=RGB(19,27,38), elevated=RGB(25,36,49);
constexpr COLORREF border=RGB(47,64,80), muted=RGB(143,161,182), white=RGB(236,245,251);
constexpr COLORREF accent=RGB(104,231,210), amber=RGB(247,173,104), blue=RGB(110,170,245);
constexpr std::array views{L"Exterior",L"Transparent block",L"Mechanical cutaway",L"Exploded view",
    L"Cylinder pressure",L"Pipe pressure",L"Gas temperature",L"Gas velocity",L"Gas density",L"Cylinder inspection"};
constexpr std::array charts{L"Dyno curve",L"Cylinder pressure",L"Cylinder volume",L"P–V diagram",
    L"Intake pressure",L"Exhaust pressure",L"Gas temperature",L"Gas velocity",L"Waveform",L"Spectrum"};
constexpr std::array speeds{0.001,0.01,0.05,0.10,0.25,0.50,1.0,2.0};
constexpr std::array cells{0.001,0.002,0.005,0.010,0.015,0.020};
constexpr std::array buffers{128,256,512,1024,2048};
constexpr unsigned maxMenuWorkers=12;

RECT rectangle(int x,int y,int w,int h) { return {x,y,x+w,y+h}; }
std::wstring text(double value,int decimals=0) {
    std::wostringstream out;
    out.imbue(std::locale::classic());
    out<<std::fixed<<std::setprecision(decimals)<<value;
    return out.str();
}
std::wstring widen(std::string_view value) { return {value.begin(),value.end()}; }

struct Painter {
    HDC dc;
    HFONT small{}, label{}, big{}, head{};
    explicit Painter(HDC target):dc(target) {
        small=font(13,FW_NORMAL);
        label=font(15,FW_SEMIBOLD);
        big=font(27,FW_SEMIBOLD);
        head=font(22,FW_SEMIBOLD);
        SetBkMode(dc,TRANSPARENT);
    }
    ~Painter() { for(auto item:{small,label,big,head}) DeleteObject(item); }
    static HFONT font(int size,int weight) {
        return CreateFontW(-size,0,0,0,weight,FALSE,FALSE,FALSE,DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,
                           CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");
    }
    void fill(RECT r,COLORREF color) {
        const auto brush=CreateSolidBrush(color);
        FillRect(dc,&r,brush);
        DeleteObject(brush);
    }
    void stroke(RECT r,COLORREF color) {
        const auto brush=CreateSolidBrush(color);
        FrameRect(dc,&r,brush);
        DeleteObject(brush);
    }
    void line(int x,int y,int x1,int y1,COLORREF color,int thickness=1) {
        const auto pen=CreatePen(PS_SOLID,thickness,color);
        const auto old=SelectObject(dc,pen);
        MoveToEx(dc,x,y,nullptr);
        LineTo(dc,x1,y1);
        SelectObject(dc,old);
        DeleteObject(pen);
    }
    void polyline(const std::vector<POINT>& points,COLORREF color,int thickness) {
        if(points.size()<2) return;
        const auto pen=CreatePen(PS_SOLID,thickness,color);
        const auto old=SelectObject(dc,pen);
        Polyline(dc,points.data(),static_cast<int>(points.size()));
        SelectObject(dc,old);
        DeleteObject(pen);
    }
    void str(RECT r,const std::wstring& string,COLORREF color,HFONT font,UINT mode=DT_LEFT) {
        const auto old=SelectObject(dc,font);
        SetTextColor(dc,color);
        DrawTextW(dc,string.c_str(),static_cast<int>(string.size()),&r,mode|DT_NOPREFIX|DT_SINGLELINE|DT_VCENTER|DT_END_ELLIPSIS);
        SelectObject(dc,old);
    }
};

struct ConfigEditor {
    HWND edit{}, window{};
    std::wstring source;
    std::optional<EngineConfig> result;
    bool done{};
};

LRESULT CALLBACK editorProc(HWND dialog,UINT message,WPARAM wp,LPARAM lp) {
    if(message==WM_NCCREATE) {
        const auto params=reinterpret_cast<CREATESTRUCT*>(lp);
        SetWindowLongPtrW(dialog,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(params->lpCreateParams));
    }
    const auto editor=reinterpret_cast<ConfigEditor*>(GetWindowLongPtrW(dialog,GWLP_USERDATA));
    if(!editor) return DefWindowProcW(dialog,message,wp,lp);
    if(message==WM_CREATE) {
        editor->edit=CreateWindowExW(WS_EX_CLIENTEDGE,L"EDIT",editor->source.c_str(),
            WS_CHILD|WS_VISIBLE|WS_VSCROLL|WS_HSCROLL|WS_TABSTOP|ES_MULTILINE|ES_WANTRETURN|ES_AUTOVSCROLL|ES_AUTOHSCROLL,
            12,12,700,535,dialog,reinterpret_cast<HMENU>(101),nullptr,nullptr);
        const auto fixed=GetStockObject(ANSI_FIXED_FONT);
        SendMessageW(editor->edit,WM_SETFONT,reinterpret_cast<WPARAM>(fixed),TRUE);
        SendMessageW(editor->edit,EM_SETLIMITTEXT,100000,0);
        CreateWindowExW(0,L"BUTTON",L"Apply and reset",WS_CHILD|WS_VISIBLE|WS_TABSTOP|BS_DEFPUSHBUTTON,
            12,560,153,29,dialog,reinterpret_cast<HMENU>(IDOK),nullptr,nullptr);
        CreateWindowExW(0,L"BUTTON",L"Cancel",WS_CHILD|WS_VISIBLE|WS_TABSTOP,
            180,560,90,29,dialog,reinterpret_cast<HMENU>(IDCANCEL),nullptr,nullptr);
        return 0;
    }
    if(message==WM_SIZE&&editor->edit) {
        const int width=LOWORD(lp),height=HIWORD(lp);
        MoveWindow(editor->edit,12,12,std::max(2,width-24),std::max(2,height-65),TRUE);
        MoveWindow(GetDlgItem(dialog,IDOK),12,height-42,153,29,TRUE);
        MoveWindow(GetDlgItem(dialog,IDCANCEL),180,height-42,90,29,TRUE);
        return 0;
    }
    if(message==WM_COMMAND&&LOWORD(wp)==IDOK) {
        const auto size=GetWindowTextLengthW(editor->edit);
        std::wstring document(static_cast<std::size_t>(size)+1,L'\0');
        GetWindowTextW(editor->edit,document.data(),size+1);
        document.resize(size);
        try {
            std::string ascii;
            ascii.reserve(document.size());
            for(const auto character:document) {
                if(character>127) throw std::invalid_argument("the numeric configuration requires ASCII JSON");
                ascii.push_back(static_cast<char>(character));
            }
            editor->result=parseConfig(std::move(ascii));
            DestroyWindow(dialog);
        } catch(const std::exception& cause) {
            MessageBoxA(dialog,cause.what(),"Invalid engine configuration",MB_OK|MB_ICONWARNING);
        }
        return 0;
    }
    if(message==WM_CLOSE||(message==WM_COMMAND&&LOWORD(wp)==IDCANCEL)) {
        DestroyWindow(dialog);
        return 0;
    }
    if(message==WM_DESTROY) editor->done=true;
    return DefWindowProcW(dialog,message,wp,lp);
}

std::optional<EngineConfig> editConfiguration(HWND parent,const EngineConfig& cfg) {
    const auto instance=GetModuleHandleW(nullptr);
    WNDCLASSEXW editorClass{};
    editorClass.cbSize=sizeof(editorClass);
    editorClass.hInstance=instance;
    editorClass.lpfnWndProc=editorProc;
    editorClass.hCursor=LoadCursorW(nullptr,IDC_ARROW);
    editorClass.hbrBackground=reinterpret_cast<HBRUSH>(COLOR_BTNFACE+1);
    editorClass.lpszClassName=L"KinetraConfigEditor";
    if(!RegisterClassExW(&editorClass)&&GetLastError()!=ERROR_CLASS_ALREADY_EXISTS)
        throw std::runtime_error("could not initialize configuration editor");
    ConfigEditor editor;
    for (const auto ch:configJson(cfg)) {
        if(ch=='\n') editor.source+=L'\r';
        editor.source+=static_cast<wchar_t>(ch);
    }
    editor.window=CreateWindowExW(WS_EX_DLGMODALFRAME|WS_EX_CONTROLPARENT,editorClass.lpszClassName,
        L"Engine configuration | Kinetra Dynamics",WS_OVERLAPPEDWINDOW|WS_VISIBLE,
        CW_USEDEFAULT,CW_USEDEFAULT,760,645,parent,nullptr,instance,&editor);
    if(!editor.window) throw std::runtime_error("could not open configuration editor");
    EnableWindow(parent,FALSE);
    SetFocus(editor.edit);
    MSG message{};
    while(!editor.done) {
        const auto status=GetMessageW(&message,nullptr,0,0);
        if(status<=0) {
            if(status==0) PostQuitMessage(static_cast<int>(message.wParam));
            if(IsWindow(editor.window)) DestroyWindow(editor.window);
            break;
        }
        if(!IsDialogMessageW(editor.window,&message)) {
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
    }
    EnableWindow(parent,TRUE);
    SetActiveWindow(parent);
    return std::move(editor.result);
}

enum class Action {
    start,stop,pause,step,reset,view,cylinder,pipe,graph,speed,cell,component,audio,device,block,record,tone,
    open,save,home,renderScale,dyno,brake,throttle,opacity,probe,clearChart,backend,edit,engine
};

struct Hit { RECT where; Action action; };

struct Options {
    std::filesystem::path config, capture, log, ir;
    std::string engine;
    double seconds{5};
    bool cuda{};
    unsigned threads{0}; // 0 selects defaultWorkerCount() during init.
    Script script{Script::start};
    ExhaustSource source{ExhaustSource::runner};
};

class Application {
public:
    explicit Application(Options options) : options_(std::move(options)) {}
    int run(HINSTANCE instance,int show);
    LRESULT dispatch(HWND window,UINT message,WPARAM wp,LPARAM lp);
    LRESULT viewport(HWND window,UINT message,WPARAM wp,LPARAM lp);

private:
    void init();
    void tick();
    void layout();
    void paint();
    void graph(Painter& painter,RECT chart);
    void apply(Action action,int x,int y,const RECT& bounds);
    void reset();
    void outputDevice();
    void chooseFile(bool save,bool audio);
    void finishSmoke();
    void setupPopup(HMENU menu,Action action);
    void choose(Action action,unsigned index);
    void fail(const std::exception& cause);
    void add(Painter& p,RECT r,Action action,std::wstring name,bool selected=false,bool primary=false);
    void slider(Painter& p,RECT r,Action action,std::wstring label,double value,std::wstring display);
    [[nodiscard]] std::wstring pipeName(int index) const;
    [[nodiscard]] Sample selectedPipe() const;

    Options options_;
    HWND window_{}, view_{};
    std::filesystem::path executablePath_;
    int enginePreset_{-1};
    EngineConfig config_;
    std::vector<PipeLocation> pipes_;
    std::unique_ptr<Renderer> renderer_;
    AudioQueue audio_;
    std::unique_ptr<Bench> bench_;
    std::unique_ptr<WavePlayer> player_;
    std::vector<AudioDevice> devices_;
    Published output_;
    ViewSettings settings_;
    RuntimeControl controls_;
    std::vector<Hit> hits_;
    std::optional<Hit> dragging_;
    std::wstring error_;
    int width_{},height_{},sideX_{},bottomY_{},graph_{},device_{},block_{1},dragButton_{};
    int frameCount_{};
    std::uint64_t totalFrames_{};
    POINT cursor_{};
    bool startHeld_{},forcePaint_{};
    double fps_{},fpsWall_{},rpmCeiling_{9000},avgCpu_{},avgGpu_{};
    std::array<std::array<float,2>,100> curve_{};
    std::array<bool,100> curveValid_{};
    double lastPoint_{};
    Clock::time_point opened_{},runUntil_{},starterUntil_{},lastFPS_{},lastPaint_{};
};

LRESULT CALLBACK mainProc(HWND window,UINT message,WPARAM wp,LPARAM lp) {
    if(message==WM_NCCREATE) {
        const auto* params=reinterpret_cast<CREATESTRUCT*>(lp);
        SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(params->lpCreateParams));
    }
    const auto instance=reinterpret_cast<Application*>(GetWindowLongPtrW(window,GWLP_USERDATA));
    if(instance) return instance->dispatch(window,message,wp,lp);
    return DefWindowProcW(window,message,wp,lp);
}

LRESULT CALLBACK viewProc(HWND window,UINT message,WPARAM wp,LPARAM lp) {
    if(message==WM_NCCREATE) {
        const auto* params=reinterpret_cast<CREATESTRUCT*>(lp);
        SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(params->lpCreateParams));
    }
    const auto instance=reinterpret_cast<Application*>(GetWindowLongPtrW(window,GWLP_USERDATA));
    if(instance) return instance->viewport(window,message,wp,lp);
    return DefWindowProcW(window,message,wp,lp);
}

int Application::run(HINSTANCE instance,int show) {
    WNDCLASSEXW mainClass{};
    mainClass.cbSize=sizeof(mainClass);
    mainClass.hInstance=instance;
    mainClass.lpfnWndProc=mainProc;
    mainClass.lpszClassName=L"KinetraWorkbench";
    mainClass.hCursor=LoadCursorW(nullptr,IDC_ARROW);
    WNDCLASSEXW viewClass=mainClass;
    viewClass.style=CS_OWNDC;
    viewClass.lpfnWndProc=viewProc;
    viewClass.lpszClassName=L"KinetraViewport";
    if(!RegisterClassExW(&mainClass)||!RegisterClassExW(&viewClass)) throw std::runtime_error("could not register desktop windows");
    window_=CreateWindowExW(0,mainClass.lpszClassName,L"Kinetra Dynamics | Engine Test Bench",
                            WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,CW_USEDEFAULT,CW_USEDEFAULT,1450,930,nullptr,nullptr,instance,this);
    if(!window_) throw std::runtime_error("could not create desktop window");
    view_=CreateWindowExW(0,viewClass.lpszClassName,L"3D engine viewport",WS_CHILD|WS_VISIBLE|WS_CLIPSIBLINGS,
                          0,0,10,10,window_,nullptr,instance,this);
    if(!view_) throw std::runtime_error("could not create engine viewport");
    init();
    ShowWindow(window_,options_.capture.empty()?show:SW_SHOWNOACTIVATE);
    UpdateWindow(window_);
    layout();
    if(!SetTimer(window_,1,15,nullptr)) throw std::runtime_error("could not initialize display scheduler");
    MSG loop{};
    while(GetMessageW(&loop,nullptr,0,0)>0) { TranslateMessage(&loop); DispatchMessageW(&loop); }
    return static_cast<int>(loop.wParam);
}

void Application::init() {
    std::array<wchar_t,32768> executable{};
    const auto count=GetModuleFileNameW(nullptr,executable.data(),static_cast<DWORD>(executable.size()));
    executablePath_=std::filesystem::path(std::wstring_view(executable.data(),count));
    if(!options_.engine.empty()||options_.config.empty()) {
        options_.config=!options_.engine.empty()
            ? engineConfigPath(executablePath_,options_.engine)
            : defaultConfigPath(executablePath_);
    }
    enginePreset_=-1;
    for(int i=0;i<static_cast<int>(enginePresets.size());++i) {
        const auto& preset=enginePresets[static_cast<std::size_t>(i)];
        if((!options_.engine.empty()&&options_.engine==preset.id)||
           (options_.engine.empty()&&options_.config.filename()==std::string(preset.id)+".json")) {
            enginePreset_=i; break;
        }
    }
    config_=loadConfig(options_.config);
    if(options_.threads==0) options_.threads=defaultWorkerCount();
    controls_.cuda=options_.cuda;
    controls_.threads=options_.threads;
    renderer_=std::make_unique<Renderer>(view_);
    const Engine reference(config_);
    renderer_->rebuild(reference);
    pipes_=reference.locations();
    bench_=std::make_unique<Bench>(config_,audio_,options_.ir,options_.source);
    devices_=audioDevices();
    outputDevice();
    rpmCeiling_=std::ceil(config_.limitRpm/1000)*1000;
    const auto now=Clock::now();
    opened_=lastFPS_=lastPaint_=now;
    if(!options_.capture.empty()) {
        controls_.paused=false;
        controls_.script=options_.script;
        controls_.engine.ignition=true;
        starterUntil_=now+std::chrono::seconds(3);
        runUntil_=now+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(options_.seconds));
    }
}

void Application::layout() {
    if(!window_) return;
    RECT rect{};
    GetClientRect(window_,&rect);
    width_=rect.right;
    height_=rect.bottom;
    sideX_=width_-338;
    bottomY_=height_-222;
    if(view_) MoveWindow(view_,19,111,std::max(2,sideX_-34),std::max(2,bottomY_-123),FALSE);
    forcePaint_=true;
}

void Application::tick() {
    if(!renderer_) return;
    const auto now=Clock::now();
    controls_.engine.starter=startHeld_||now<starterUntil_;
    controls_.cylinder=settings_.cylinder;
    controls_.pipe=std::max(0,settings_.pipe);
    bench_->submit(controls_);
    output_=bench_->read();
    const auto& frame=output_.frame;
    if (frame.state.time>lastPoint_+0.04) {
        lastPoint_=frame.state.time;
        const int bucket=std::clamp(static_cast<int>(frame.rpm/rpmCeiling_*99),0,99);
        if(frame.rpm>500) {
            const float blend=curveValid_[bucket]?0.18f:1;
            curve_[bucket][0]=std::lerp(curve_[bucket][0],static_cast<float>(frame.torque),blend);
            curve_[bucket][1]=std::lerp(curve_[bucket][1],static_cast<float>(frame.power/1000),blend);
            curveValid_[bucket]=true;
        }
    }
    const double since=std::chrono::duration<double>(now-output_.at).count();
    renderer_->draw(frame,settings_,std::clamp(since/0.028,0.0,1.0));
    ++frameCount_;
    ++totalFrames_;
    avgCpu_+=(renderer_->cpuMs()-avgCpu_)*0.07;
    avgGpu_+=(renderer_->gpuMs()-avgGpu_)*0.07;
    fpsWall_=std::chrono::duration<double>(now-lastFPS_).count();
    if(fpsWall_>0.5) { fps_=frameCount_/fpsWall_; frameCount_=0; lastFPS_=now; }
    if(forcePaint_||now-lastPaint_>std::chrono::milliseconds(42)) {
        InvalidateRect(window_,nullptr,FALSE);
        lastPaint_=now;
        forcePaint_=false;
    }
    if(!options_.capture.empty()&&now>=runUntil_) finishSmoke();
}

void Application::add(Painter& p,RECT r,Action action,std::wstring name,bool selected,bool primary) {
    const auto color=primary?accent:selected?RGB(28,66,65):elevated;
    p.fill(r,color);
    p.stroke(r,primary?accent:selected?RGB(49,121,111):border);
    p.str(r,name,primary?RGB(9,24,28):selected?accent:white,p.label,DT_CENTER);
    hits_.push_back({r,action});
}

void Application::slider(Painter& p,RECT r,Action action,std::wstring label,double value,std::wstring display) {
    p.str(rectangle(r.left,r.top,r.right-r.left,18),label,muted,p.small);
    p.str(rectangle(r.left,r.top,r.right-r.left,18),display,white,p.label,DT_RIGHT);
    const int end=r.left+static_cast<int>((r.right-r.left)*std::clamp(value,0.0,1.0));
    p.fill(rectangle(r.left,r.top+24,r.right-r.left,5),border);
    p.fill(rectangle(r.left,r.top+24,end-r.left,5),accent);
    p.fill(rectangle(end-3,r.top+21,7,11),white);
    hits_.push_back({r,action});
}

Sample Application::selectedPipe() const {
    const auto& fields=output_.frame.pipes;
    if(fields.empty()) return {};
    const auto& probe=fields[std::clamp(settings_.pipe,0,static_cast<int>(fields.size()-1))];
    if(probe.empty()) return {};
    return probe[static_cast<std::size_t>((probe.size()-1)*controls_.cellFraction)];
}

std::wstring Application::pipeName(int index) const {
    if(index<0||index>=static_cast<int>(pipes_.size())) return L"All ducts";
    const auto location=pipes_[index];
    const std::wstring n=std::to_wstring(location.number+1);
    switch(location.role) {
    case PipeRole::intake: return L"Intake runner "+n;
    case PipeRole::exhaust: return L"Exhaust runner "+n;
    case PipeRole::airbox: return config_.intakeBranches()==2 ? L"Airbox inlet "+n : L"Airbox inlet";
    case PipeRole::tailpipe: return L"Tailpipe bank "+n;
    case PipeRole::resonator: return L"Resonator bank "+n;
    case PipeRole::crossover: return L"Exhaust crossover "+n;
    }
    return L"";
}

void Application::paint() {
    PAINTSTRUCT region{};
    const auto target=BeginPaint(window_,&region);
    if(width_<1||height_<1) { EndPaint(window_,&region); return; }
    const auto memory=CreateCompatibleDC(target);
    const auto bitmap=CreateCompatibleBitmap(target,width_,height_);
    const auto original=SelectObject(memory,bitmap);
    {
        Painter p(memory);
        hits_.clear();
        p.fill(rectangle(0,0,width_,height_),background);
        p.fill(rectangle(0,0,width_,64),panel);
        p.fill(rectangle(0,63,width_,1),border);
        p.fill(rectangle(20,18,4,30),accent);
        p.str(rectangle(35,12,230,30),L"Kinetra Dynamics",white,p.head);
        p.str(rectangle(35,40,230,16),L"ENGINE TEST BENCH",muted,p.small);
        const std::wstring label=config_.banks.size()==8?L"4.2 CROSSPLANE V8":
            config_.banks.size()==6&&config_.bankAngle==0?L"3.2 INLINE-6":
            config_.banks.size()==6&&config_.bankAngle==180?L"4.0 BOXER-6":
            config_.banks.size()==4&&config_.bankAngle==0?L"INLINE-4":
            std::to_wstring(config_.banks.size())+L"-CYLINDER ENGINE";
        p.str(rectangle(264,16,260,32),label,accent,p.label);
        p.str(rectangle(524,16,190,32),controls_.paused?L"PAUSED":output_.frame.state.rpm()>100?L"RUNNING":L"READY",
              controls_.paused?amber:accent,p.label);
        add(p,rectangle(width_-391,16,98,33),Action::edit,L"Edit JSON");
        add(p,rectangle(width_-282,16,126,33),Action::open,L"Open engine");
        add(p,rectangle(width_-143,16,122,33),Action::save,L"Save engine");

        p.fill(rectangle(19,76,sideX_-34,35),panel);
        add(p,rectangle(27,79,174,28),Action::view,views[static_cast<int>(settings_.mode)]);
        add(p,rectangle(211,79,97,28),Action::cylinder,L"Cylinder "+std::to_wstring(settings_.cylinder+1));
        add(p,rectangle(318,79,138,28),Action::pipe,pipeName(settings_.pipe));
        add(p,rectangle(466,79,109,28),Action::component,L"Components");
        add(p,rectangle(585,79,70,28),Action::home,L"Home");
        add(p,rectangle(664,79,96,28),Action::engine,L"Engine");
        const auto field=selectedPipe();
        if(settings_.pipe>=0&&sideX_>900) {
            const auto stats=text(field.pressure/1000)+L" kPa   "+text(field.temperature)+L" K   "+text(field.velocity)+L" m/s";
            p.str(rectangle(768,80,sideX_-793,28),stats,muted,p.small,DT_RIGHT);
        }
        p.stroke(rectangle(18,110,sideX_-32,bottomY_-121),border);

        const int sx=sideX_, sy=76, sw=319;
        p.fill(rectangle(sx,sy,sw,height_-sy-16),panel);
        p.stroke(rectangle(sx,sy,sw,height_-sy-16),border);
        p.str(rectangle(sx+15,sy+11,220,24),L"Engine controls",white,p.label);
        const auto rpm=output_.frame.rpm;
        p.str(rectangle(sx+15,sy+42,250,42),text(rpm)+L" RPM",white,p.big);
        if(output_.frame.state.limiter)
            p.str(rectangle(sx+220,sy+51,80,24),L"LIMITER",amber,p.label,DT_RIGHT);
        const int meter=static_cast<int>((sw-32)*std::clamp(rpm/rpmCeiling_,0.0,1.0));
        p.fill(rectangle(sx+16,sy+85,sw-32,6),border);
        p.fill(rectangle(sx+16,sy+85,meter,6),rpm>0.9*config_.limitRpm?amber:accent);
        add(p,rectangle(sx+15,sy+107,100,31),Action::start,L"Start",false,true);
        add(p,rectangle(sx+124,sy+107,82,31),Action::stop,L"Stop");
        add(p,rectangle(sx+215,sy+107,87,31),Action::pause,controls_.paused?L"Resume":L"Pause",controls_.paused);
        slider(p,rectangle(sx+17,sy+154,sw-35,40),Action::throttle,L"Throttle",controls_.engine.throttle,text(controls_.engine.throttle*100)+L" %");
        slider(p,rectangle(sx+17,sy+202,sw-35,40),Action::brake,controls_.dynamometer?L"Dyno setpoint":L"Dyno brake",
               controls_.dynamometer?(controls_.dynoRpm-900)/(config_.limitRpm-900):controls_.engine.brake/650,
               controls_.dynamometer?text(controls_.dynoRpm)+L" RPM":text(controls_.engine.brake)+L" N·m");
        add(p,rectangle(sx+15,sy+250,117,28),Action::dyno,controls_.dynamometer?L"Speed hold":L"Torque load",controls_.dynamometer);
        add(p,rectangle(sx+140,sy+250,72,28),Action::step,L"Step");
        add(p,rectangle(sx+221,sy+250,81,28),Action::reset,L"Reset");

        const int ty=sy+296;
        p.line(sx+15,ty-4,sx+sw-15,ty-4,border);
        const auto& state=output_.frame.state;
        const bool splitIntake=config_.intakePlenums()==2;
        const auto intakePressure=splitIntake
            ? text(state.plenumPressure[0]/1000,1)+L" / "+text(state.plenumPressure[1]/1000,1)+L" kPa"
            : text(state.intakePressure/1000,1)+L" kPa";
        const std::array items{
            std::pair{L"Shaft torque",text(output_.frame.torque,1)+L" N·m"},
            std::pair{L"Shaft power",text(output_.frame.power/1000,1)+L" kW"},
            std::pair{L"Fuel flow",text(output_.frame.fuelRate*3600,2)+L" kg/h"},
            std::pair{splitIntake?L"Intake plenums":L"Intake plenum",intakePressure},
            std::pair{L"Exhaust collector",text(state.exhaustPressure/1000,1)+L" kPa"},
            std::pair{L"Exhaust gas",text(state.exhaustTemperature)+L" K"}
        };
        for(int i=0;i<static_cast<int>(items.size());++i) {
            p.str(rectangle(sx+17,ty+22*i,162,20),items[i].first,muted,p.small);
            p.str(rectangle(sx+174,ty+22*i,127,20),items[i].second,white,p.label,DT_RIGHT);
        }
        const auto cylinder=std::min(settings_.cylinder,static_cast<int>(output_.frame.cylinders.size())-1);
        p.str(rectangle(sx+17,ty+132,160,20),L"Selected cylinder",muted,p.small);
        p.str(rectangle(sx+151,ty+132,150,20),cylinder>=0?text(output_.frame.cylinders[cylinder].temperature)+L" K":L"—",white,p.label,DT_RIGHT);
        const int cy=ty+163;
        add(p,rectangle(sx+15,cy,85,27),Action::speed,text(controls_.speed,controls_.speed<0.01?3:2)+L" ×");
        add(p,rectangle(sx+109,cy,83,27),Action::cell,text(config_.dx*1000)+L" mm");
        add(p,rectangle(sx+201,cy,102,27),Action::renderScale,L"Render scale");
        add(p,rectangle(sx+15,cy+35,85,27),Action::audio,controls_.sound?L"Audio on":L"Audio off",controls_.sound);
        add(p,rectangle(sx+109,cy+35,83,27),Action::device,L"Device");
        add(p,rectangle(sx+201,cy+35,102,27),Action::block,std::to_wstring(buffers[block_])+L" frames");
        add(p,rectangle(sx+15,cy+70,128,27),Action::record,output_.recording.empty()?L"Record WAV":L"Stop recording",!output_.recording.empty());
        add(p,rectangle(sx+152,cy+70,151,27),Action::tone,L"Device test tone",controls_.testTone);
        const int diag=height_-64;
        if(diag>cy+153) {
            slider(p,rectangle(sx+17,cy+106,sw-35,37),Action::opacity,L"Block opacity",settings_.opacity,
                   text(settings_.opacity*100)+L" %");
        }
        if(diag>cy+106) {
            add(p,rectangle(sx+15,diag-3,93,22),Action::backend,
                output_.cuda?L"CUDA":L"CPU × "+std::to_wstring(output_.threads));
            p.str(rectangle(sx+117,diag,sw-132,17),std::to_wstring(output_.frame.cells)+L" cells  •  "+text(output_.frame.cfdRate/1000,1)+L" kHz CFD",muted,p.small,DT_RIGHT);
            p.str(rectangle(sx+16,diag+19,sw-29,17),text(fps_)+L" FPS  •  GPU "+text(avgGpu_,1)+L" ms  •  "+text(output_.frame.throughput,2)+L" × physics",muted,p.small);
        }

        const RECT box=rectangle(19,bottomY_,sideX_-34,204);
        p.fill(box,panel);
        p.stroke(box,border);
        add(p,rectangle(28,bottomY_+9,158,29),Action::graph,charts[graph_]);
        if(graph_==0) add(p,rectangle(195,bottomY_+9,105,29),Action::clearChart,L"Clear curve");
        if((graph_==6||graph_==7)&&box.right>545)
            slider(p,rectangle(215,bottomY_+9,242,35),Action::probe,L"Selected duct probe",controls_.cellFraction,text(100*controls_.cellFraction)+L" %");
        const std::wstring latency=player_?text(player_->latencyMs(),1)+L" ms audio queue  •  "+
                                     std::to_wstring(player_->underruns())+L" underrun blocks":L"Audio device unavailable";
        p.str(rectangle(box.right-374,bottomY_+9,363,29),latency,muted,p.small,DT_RIGHT);
        graph(p,rectangle(30,bottomY_+48,box.right-42,144));
        const auto error=output_.error.empty()?error_:widen(output_.error);
        if(!error.empty()) {
            p.fill(rectangle(20,height_-40,sideX_-37,22),RGB(65,36,39));
            p.str(rectangle(28,height_-40,sideX_-59,22),error,amber,p.small);
        }
    }
    BitBlt(target,0,0,width_,height_,memory,0,0,SRCCOPY);
    SelectObject(memory,original);
    DeleteObject(bitmap);
    DeleteDC(memory);
    EndPaint(window_,&region);
}

void Application::graph(Painter& p,RECT r) {
    const int left=r.left+51,right=r.right-33,top=r.top+8,bottom=r.bottom-23;
    if(right<=left||bottom<=top) return;
    const auto location=[&](double x,double y) -> POINT {
        return {left+static_cast<long>(std::clamp(x,0.0,1.0)*(right-left)),
                bottom-static_cast<long>(std::clamp(y,0.0,1.0)*(bottom-top))};
    };
    auto axis=[&](double xMaximum,double yMin,double yMax,const wchar_t* xUnits,const wchar_t* yUnits,int yDecimals) {
        for(int i=0;i<5;++i) {
            const auto v=location(i/4.0,i/4.0);
            p.line(left,v.y,right,v.y,border);
            p.line(v.x,top,v.x,bottom,border);
            p.str(rectangle(r.left,v.y-7,45,14),text(std::lerp(yMin,yMax,i/4.0),yDecimals),muted,p.small,DT_RIGHT);
            p.str(rectangle(v.x-25,bottom+4,50,16),text(xMaximum*i/4.0,xMaximum<2?2:0),muted,p.small,DT_CENTER);
        }
        p.str(rectangle(r.left+4,r.top-8,43,14),yUnits,muted,p.small);
        p.str(rectangle(right-49,bottom+4,76,16),xUnits,muted,p.small,DT_RIGHT);
    };
    if(graph_==0) {
        axis(rpmCeiling_,0,650,L"RPM",L"N·m",0);
        std::vector<POINT> torque,power;
        for(int i=0;i<100;++i) if(curveValid_[i]) {
            torque.push_back(location(i/99.0,curve_[i][0]/650));
            power.push_back(location(i/99.0,curve_[i][1]/350));
        }
        p.polyline(torque,accent,2);
        p.polyline(power,blue,2);
        p.str(rectangle(right-240,top+3,119,19),L"●  Torque",accent,p.small,DT_RIGHT);
        p.str(rectangle(right-124,top+3,115,19),L"●  Power / 350 kW",blue,p.small,DT_RIGHT);
        return;
    }
    if(graph_==8||graph_==9) {
        std::vector<POINT> points;
        const auto& samples=output_.waveform;
        if(graph_==8) {
            axis(10.667,-1,1,L"ms",L"FS",1);
            for(std::size_t i=0;i<samples.size();++i)
                points.push_back(location(i/static_cast<double>(samples.size()-1),0.5+0.25*(samples[i].left+samples[i].right)));
        } else {
            axis(24,-100,0,L"kHz",L"dBFS",0);
            std::array<std::complex<double>,512> bins{};
            for(std::size_t i=0,j=0;i<bins.size();++i) {
                const double taper=0.5-0.5*std::cos(2*pi*i/(bins.size()-1));
                bins[j]=taper*0.5*(samples[i].left+samples[i].right);
                std::size_t bit=bins.size()/2;
                while(bit&&(j&bit)) { j^=bit; bit>>=1; }
                j^=bit;
            }
            for(std::size_t n=2;n<=bins.size();n*=2) {
                const auto rotation=std::polar(1.0,-2*pi/n);
                for(std::size_t offset=0;offset<bins.size();offset+=n) {
                    std::complex<double> phase=1;
                    for(std::size_t i=0;i<n/2;++i) {
                        const auto a=bins[offset+i],b=bins[offset+i+n/2]*phase;
                        bins[offset+i]=a+b;
                        bins[offset+i+n/2]=a-b;
                        phase*=rotation;
                    }
                }
            }
            for(std::size_t i=0;i<=bins.size()/2;++i) {
                const double db=20*std::log10(std::max(1e-6,4*std::abs(bins[i])/bins.size()));
                points.push_back(location(2.0*i/bins.size(),1+db/100));
            }
        }
        p.polyline(points,accent,2);
        return;
    }
    const auto& a=output_.probes;
    const std::array lower{0.0,0.0,0.0,0.0,0.0,45.0,250.0,-160.0};
    const std::array upper{1.0,10.0,static_cast<double>(config_.pistonArea()*config_.stroke*1.14e6),
        10.0,130.0,165.0,1500.0,160.0};
    const double volume=upper[2];
    const double xMaximum=graph_==3?volume:graph_<=2?720:128;
    const auto unit=graph_==1||graph_==3?L"MPa":graph_==2?L"cm³":graph_==6?L"K":graph_==7?L"m/s":L"kPa";
    axis(xMaximum,lower[graph_],upper[graph_],graph_==3?L"cm³":graph_<=2?L"deg":L"ms",unit,0);
    std::vector<POINT> points;
    double prior=0;
    for(std::size_t i=0;i<a.size();++i) {
        if(a[i].volume<=0) continue;
        const double x=graph_==3?a[i].volume*1e6/volume:graph_<=2?a[i].angle/720.0:i/static_cast<double>(a.size()-1);
        if(graph_<=2&&x+0.5<prior) { p.polyline(points,accent,2); points.clear(); }
        const std::array values{0.0,a[i].cylinderPressure/1e6,a[i].volume*1e6,a[i].cylinderPressure/1e6,
             a[i].intakePressure/1000.0,a[i].exhaustPressure/1000.0,double(a[i].temperature),double(a[i].velocity)};
        const double y=(values[graph_]-lower[graph_])/(upper[graph_]-lower[graph_]);
        points.push_back(location(x,y));
        prior=x;
    }
    p.polyline(points,accent,2);
}

void Application::reset() {
    config_.validate();
    const Engine reference(config_);
    renderer_->rebuild(reference);
    pipes_=reference.locations();
    controls_.paused=true;
    controls_.engine.ignition=false;
    controls_.engine.starter=false;
    starterUntil_={};
    settings_.cylinder=0;
    settings_.pipe=-1;
    bench_->submit(controls_);
    bench_->reset(config_);
    curveValid_.fill(false);
    lastPoint_=0;
    rpmCeiling_=std::ceil(config_.limitRpm/1000)*1000;
}

void Application::outputDevice() {
    player_.reset();
    try {
        player_=std::make_unique<WavePlayer>(audio_,devices_[device_].id,buffers[block_]);
        error_.clear();
    } catch (const std::exception& cause) {
        error_=widen(cause.what());
    }
}

void Application::chooseFile(bool save,bool audio) {
    std::array<wchar_t,32768> name{};
    if(audio) wcscpy_s(name.data(),name.size(),L"kinetra-session.wav");
    OPENFILENAMEW dialog{};
    dialog.lStructSize=sizeof(dialog);
    dialog.hwndOwner=window_;
    dialog.lpstrFile=name.data();
    dialog.nMaxFile=static_cast<DWORD>(name.size());
    dialog.lpstrFilter=audio?L"Wave audio (*.wav)\0*.wav\0\0":L"Engine configuration (*.json)\0*.json\0\0";
    dialog.lpstrDefExt=audio?L"wav":L"json";
    dialog.Flags=OFN_EXPLORER|OFN_NOCHANGEDIR|(save?OFN_OVERWRITEPROMPT:OFN_FILEMUSTEXIST);
    if(!(save?GetSaveFileNameW(&dialog):GetOpenFileNameW(&dialog))) return;
    if(audio) bench_->toggleRecording(name.data());
    else if(save) saveConfig(config_,name.data());
    else {
        auto candidate=loadConfig(name.data());
        config_=std::move(candidate);
        options_.config=std::filesystem::path(name.data());
        options_.engine.clear();
        enginePreset_=-1;
        reset();
    }
}

void Application::setupPopup(HMENU menu,Action action) {
    const auto item=[&](unsigned i,const std::wstring& name,bool selected=false) {
        AppendMenuW(menu,MF_STRING|(selected?MF_CHECKED:0),i+1,name.c_str());
    };
    switch(action) {
    case Action::view:
        for(unsigned i=0;i<views.size();++i) item(i,views[i],i==static_cast<unsigned>(settings_.mode));
        break;
    case Action::cylinder:
        for(unsigned i=0;i<config_.banks.size();++i) item(i,L"Cylinder "+std::to_wstring(i+1),i==settings_.cylinder);
        break;
    case Action::pipe:
        item(0,L"All ducts",settings_.pipe<0);
        for(unsigned i=0;i<pipes_.size();++i) item(i+1,pipeName(static_cast<int>(i)),i==settings_.pipe);
        break;
    case Action::graph:
        for(unsigned i=0;i<charts.size();++i) item(i,charts[i],i==graph_);
        break;
    case Action::speed:
        for(unsigned i=0;i<speeds.size();++i) item(i,text(speeds[i],speeds[i]<0.01?3:2)+L" ×",speeds[i]==controls_.speed);
        break;
    case Action::cell:
        for(unsigned i=0;i<cells.size();++i) item(i,text(cells[i]*1000)+L" mm (reset engine)",cells[i]==config_.dx);
        break;
    case Action::component:
        item(0,L"Block",settings_.block); item(1,L"Cylinder heads",settings_.heads);
        item(2,L"Pistons and connecting rods",settings_.pistons); item(3,L"Crankshaft and flywheel",settings_.crank);
        item(4,L"Valves and camshafts",settings_.valves); item(5,L"Intake system",settings_.intake);
        item(6,L"Exhaust system",settings_.exhaust);
        break;
    case Action::audio:
        item(0,L"Playback",controls_.sound); item(1,L"Exhaust radiation",controls_.audio.exhaust);
        item(2,L"Intake radiation",controls_.audio.intake); item(3,L"Mechanical vibration",controls_.audio.mechanical);
        item(4,L"Flow turbulence",controls_.audio.turbulence);
        break;
    case Action::device:
        for(unsigned i=0;i<devices_.size();++i) item(i,devices_[i].name,i==device_);
        break;
    case Action::block:
        for(unsigned i=0;i<buffers.size();++i) item(i,std::to_wstring(buffers[i])+L" frames",i==block_);
        break;
    case Action::renderScale:
        item(0,L"50 %"); item(1,L"75 %"); item(2,L"100 %"); item(3,L"125 %"); item(4,L"150 %");
        break;
    case Action::backend:
        for(unsigned i=0;i<maxMenuWorkers;++i) item(i,L"CPU, "+std::to_wstring(i+1)+L" workers",!controls_.cuda&&controls_.threads==i+1);
#ifdef KINETRA_HAS_CUDA
        item(maxMenuWorkers,L"CUDA",controls_.cuda);
#endif
        break;
    case Action::engine:
        for(unsigned i=0;i<enginePresets.size();++i) {
            const auto& preset=enginePresets[i];
            item(i,std::wstring(preset.label.begin(),preset.label.end()),static_cast<int>(i)==enginePreset_);
        }
        break;
    default: break;
    }
}

void Application::choose(Action action,unsigned index) {
    switch(action) {
    case Action::view: settings_.mode=static_cast<View>(index); break;
    case Action::cylinder: settings_.cylinder=static_cast<int>(index); break;
    case Action::pipe: settings_.pipe=static_cast<int>(index)-1; break;
    case Action::graph: graph_=static_cast<int>(index); break;
    case Action::speed: controls_.speed=speeds[index]; break;
    case Action::cell: {
        auto candidate=config_;
        candidate.dx=cells[index];
        candidate.validate();
        config_=std::move(candidate);
        reset();
        break;
    }
    case Action::component: {
        const std::array flags{&settings_.block,&settings_.heads,&settings_.pistons,
            &settings_.crank,&settings_.valves,&settings_.intake,&settings_.exhaust};
        *flags[index]=!*flags[index];
        break;
    }
    case Action::audio: {
        const std::array flags{&controls_.sound,&controls_.audio.exhaust,&controls_.audio.intake,
            &controls_.audio.mechanical,&controls_.audio.turbulence};
        *flags[index]=!*flags[index];
        break;
    }
    case Action::device: device_=static_cast<int>(index); outputDevice(); break;
    case Action::block: block_=static_cast<int>(index); outputDevice(); break;
    case Action::renderScale: renderer_->setResolution(0.5+0.25*index); break;
    case Action::backend:
        controls_.cuda=index==maxMenuWorkers;
        if(!controls_.cuda) controls_.threads=index+1;
        break;
    case Action::engine: {
        if(index>=enginePresets.size()) break;
        const auto& preset=enginePresets[index];
        try {
            const auto path=engineConfigPath(executablePath_,preset.id);
            auto candidate=loadConfig(path);
            config_=std::move(candidate);
            options_.config=path;
            options_.engine=std::string(preset.id);
            enginePreset_=static_cast<int>(index);
            reset();
        } catch(const std::exception& cause) {
            error_=widen(cause.what());
        }
        break;
    }
    default: break;
    }
}

void Application::apply(Action action,int x,int y,const RECT& bounds) {
    const auto normalized=[&] { return std::clamp(double(x-bounds.left)/(bounds.right-bounds.left),0.0,1.0); };
    switch(action) {
    case Action::start:
        controls_.engine.ignition=true;
        controls_.paused=false;
        starterUntil_=Clock::now()+std::chrono::milliseconds(1450);
        break;
    case Action::stop: controls_.engine.ignition=false; starterUntil_={}; startHeld_=false; break;
    case Action::pause: controls_.paused=!controls_.paused; break;
    case Action::step: controls_.paused=true; bench_->submit(controls_); bench_->singleStep(); break;
    case Action::reset: reset(); break;
    case Action::throttle: controls_.engine.throttle=normalized(); break;
    case Action::brake:
        if(controls_.dynamometer) controls_.dynoRpm=900+normalized()*(config_.limitRpm-900);
        else controls_.engine.brake=650*normalized();
        break;
    case Action::opacity: settings_.opacity=std::clamp(normalized(),0.05,0.95); break;
    case Action::probe: controls_.cellFraction=normalized(); break;
    case Action::dyno: controls_.dynamometer=!controls_.dynamometer; break;
    case Action::tone: controls_.testTone=!controls_.testTone; break;
    case Action::clearChart: curveValid_.fill(false); break;
    case Action::record:
        if(output_.recording.empty()) chooseFile(true,true);
        else bench_->toggleRecording({});
        break;
    case Action::open: chooseFile(false,false); break;
    case Action::save: chooseFile(true,false); break;
    case Action::edit: {
        if(auto candidate=editConfiguration(window_,config_)) {
            config_=std::move(*candidate);
            reset();
        }
        break;
    }
    case Action::home: renderer_->home(); break;
    default: {
        HMENU menu=CreatePopupMenu();
        if(!menu) throw std::runtime_error("could not create options menu");
        setupPopup(menu,action);
        POINT at{x,y};
        ClientToScreen(window_,&at);
        const auto chosen=TrackPopupMenu(menu,TPM_RETURNCMD|TPM_NONOTIFY,at.x,at.y,0,window_,nullptr);
        DestroyMenu(menu);
        if(chosen) choose(action,static_cast<unsigned>(chosen-1));
        break;
    }}
    forcePaint_=true;
}

void Application::finishSmoke() {
    const bool captured=renderer_->capture(options_.capture);
    if(!options_.log.empty()) {
        std::ofstream out(options_.log);
        const auto& frame=output_.frame;
        const auto passes=renderer_->gpuPassMs();
        out<<"renderer="<<renderer_->driver()<<"\nframes="<<totalFrames_<<"\nfps="<<fps_
           <<"\nphysics_backend="<<(output_.cuda?"CUDA":"CPU")
           <<"\ngas_model="<<(config_.gasModel==1?"thermal":"constant")
           <<"\nintake_layout="<<config_.intakeLayout<<"\nintake_flap_closure="<<frame.state.intakeFlapClosure
           <<"\nphysics_workers="<<output_.threads
           <<"\ncpu_ms="<<avgCpu_<<"\ngpu_ms="<<avgGpu_
           <<"\nshadow_gpu_ms="<<passes[0]<<"\nlighting_gpu_ms="<<passes[1]<<"\nresolve_gpu_ms="<<passes[2]
           <<"\nsimulated_s="<<frame.state.time<<"\nrpm="<<frame.state.rpm()
           <<"\nintake_cam_deg="<<frame.state.intakeCamOffset/degrees<<"\nexhaust_cam_deg="<<frame.state.exhaustCamOffset/degrees
           <<"\ncfd_steps="<<frame.profile.steps<<"\ncpu_assisted_groups="<<frame.profile.cpuAssistedGroups
           <<"\nphysics_factor="<<frame.throughput
           <<"\ncfl_s="<<frame.profile.stableSeconds<<"\ncoupling_s="<<frame.profile.couplingSeconds
           <<"\nthermodynamics_s="<<frame.profile.cylinderSeconds<<"\ncfd_s="<<frame.profile.pipeSeconds
           <<"\naudio_latency_ms="<<(player_?player_->latencyMs():-1)
           <<"\naudio_underrun_blocks="<<(player_?player_->underruns():0)
           <<"\naudio_device_queue_drains="<<(player_?player_->queueDrains():0)
           <<"\nerror="<<output_.error<<"\naudio_error="<<std::filesystem::path(error_).string()<<'\n';
        if(output_.cuda) out<<"cuda_upload_s="<<frame.profile.cudaUploadSeconds
                            <<"\ncuda_compute_s="<<frame.profile.cudaComputeSeconds
                            <<"\ncuda_download_s="<<frame.profile.cudaDownloadSeconds
                            <<"\ncuda_sync_s="<<frame.profile.cudaSyncSeconds
                            <<"\ncuda_submit_s="<<frame.profile.cudaSubmitSeconds<<'\n';
    }
    KillTimer(window_,1);
    PostQuitMessage(captured&&output_.error.empty()&&totalFrames_>1?0:1);
}

void Application::fail(const std::exception& cause) {
    error_=widen(cause.what());
    forcePaint_=true;
    if(!options_.capture.empty()) {
        if(!options_.log.empty()) { std::ofstream out(options_.log); out<<cause.what()<<'\n'; }
        KillTimer(window_,1);
        PostQuitMessage(1);
    }
}

LRESULT Application::dispatch(HWND window,UINT message,WPARAM wp,LPARAM lp) {
    try {
        switch(message) {
        case WM_GETMINMAXINFO: {
            auto* info=reinterpret_cast<MINMAXINFO*>(lp);
            info->ptMinTrackSize={1050,760};
            return 0;
        }
        case WM_SIZE: layout(); return 0;
        case WM_ERASEBKGND: return 1;
        case WM_TIMER: tick(); return 0;
        case WM_PAINT: if(window_) { paint(); return 0; } break;
        case WM_LBUTTONDOWN: {
            const POINT pos{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
            for(const auto hit:hits_) if(PtInRect(&hit.where,pos)) {
                if(hit.action==Action::throttle||hit.action==Action::brake||hit.action==Action::opacity||hit.action==Action::probe) {
                    dragging_=hit;
                    SetCapture(window);
                }
                apply(hit.action,pos.x,pos.y,hit.where);
                break;
            }
            return 0;
        }
        case WM_MOUSEMOVE:
            if(dragging_) apply(dragging_->action,GET_X_LPARAM(lp),GET_Y_LPARAM(lp),dragging_->where);
            return 0;
        case WM_LBUTTONUP:
            if(dragging_) { dragging_.reset(); ReleaseCapture(); }
            return 0;
        case WM_CAPTURECHANGED: dragging_.reset(); return 0;
        case WM_KEYDOWN:
            if(wp==VK_SPACE&&!(lp&(1L<<30))) { controls_.paused=!controls_.paused; forcePaint_=true; }
            if(wp==VK_HOME&&renderer_) renderer_->home();
            if(wp==VK_RETURN&&!(lp&(1L<<30))) {
                controls_.paused=false;
                controls_.engine.ignition=true;
                startHeld_=true;
            }
            return 0;
        case WM_KEYUP: if(wp==VK_RETURN) startHeld_=false; return 0;
        case WM_CLOSE:
            KillTimer(window,1);
            player_.reset();
            bench_.reset();
            renderer_.reset();
            DestroyWindow(window);
            return 0;
        case WM_DESTROY: KillTimer(window,1); PostQuitMessage(0); return 0;
        default: break;
        }
    } catch(const std::exception& cause) { fail(cause); return 0; }
    return DefWindowProcW(window,message,wp,lp);
}

LRESULT Application::viewport(HWND window,UINT message,WPARAM wp,LPARAM lp) {
    switch(message) {
    case WM_ERASEBKGND: return 1;
    case WM_LBUTTONDOWN:
    case WM_RBUTTONDOWN:
        cursor_={GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
        dragButton_=message==WM_LBUTTONDOWN?1:2;
        SetCapture(window);
        SetFocus(window_);
        return 0;
    case WM_MOUSEMOVE:
        if(renderer_&&dragButton_) {
            const POINT at{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
            const auto dx=static_cast<float>(at.x-cursor_.x),dy=static_cast<float>(at.y-cursor_.y);
            if(dragButton_==1) renderer_->orbit(dx,dy);
            else renderer_->pan(dx,dy);
            cursor_=at;
        }
        return 0;
    case WM_LBUTTONUP:
    case WM_RBUTTONUP:
        dragButton_=0;
        ReleaseCapture();
        return 0;
    case WM_CAPTURECHANGED: dragButton_=0; return 0;
    case WM_MOUSEWHEEL:
        if(renderer_) renderer_->zoom(GET_WHEEL_DELTA_WPARAM(wp)/120.0f);
        return 0;
    default: return DefWindowProcW(window,message,wp,lp);
    }
}

} // namespace
} // namespace kinetra::desktop

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,LPWSTR,int show) {
    using namespace kinetra::desktop;
    Options options;
    int argc{};
    LPWSTR* argv=CommandLineToArgvW(GetCommandLineW(),&argc);
    if(!argv) return 1;
    try {
        for(int i=1;i<argc;++i) {
            const std::wstring option=argv[i];
            if(i+1>=argc) throw std::invalid_argument("missing command-line option value");
            if(option==L"--config") options.config=argv[++i];
            else if(option==L"--engine") {
                const std::wstring name=argv[++i];
                if(name==L"v8") options.engine="v8";
                else if(name==L"v8-single-intake") options.engine="v8-single-intake";
                else if(name==L"inline4") options.engine="inline4";
                else if(name==L"inline6") options.engine="inline6";
                else if(name==L"boxer6") options.engine="boxer6";
                else throw std::invalid_argument("expected engine v8, v8-single-intake, inline4, inline6 or boxer6");
            }
            else if(option==L"--capture") options.capture=argv[++i];
            else if(option==L"--log") options.log=argv[++i];
            else if(option==L"--ir") options.ir=argv[++i];
            else if(option==L"--source") {
                const std::wstring source=argv[++i];
                if(source==L"runner") options.source=kinetra::ExhaustSource::runner;
                else if(source==L"tailpipe") options.source=kinetra::ExhaustSource::tailpipe;
                else throw std::invalid_argument("expected runner or tailpipe exhaust source");
            }
            else if(option==L"--seconds") options.seconds=std::clamp(std::stod(argv[++i]),0.5,120.0);
            else if(option==L"--backend") {
                const std::wstring backend=argv[++i];
                if(backend!=L"cpu"&&backend!=L"cuda") throw std::invalid_argument("expected cpu or cuda backend");
                options.cuda=backend==L"cuda";
            } else if(option==L"--scenario") {
                const std::wstring name=argv[++i];
                if(name==L"start") options.script=Script::start;
                else if(name==L"full-load") options.script=Script::fullLoad;
                else throw std::invalid_argument("desktop capture accepts start or full-load scenarios");
            } else if(option==L"--threads") {
                options.threads=static_cast<unsigned>(std::stoi(argv[++i]));
                if(options.threads<1||options.threads>12) throw std::invalid_argument("expected 1 to 12 workers");
            }
            else throw std::invalid_argument("unknown command-line option");
        }
        if(!options.config.empty()&&!options.engine.empty())
            throw std::invalid_argument("cannot combine --config and --engine");
        LocalFree(argv);
        argv=nullptr;
        SetProcessDPIAware();
        Application app(options);
        return app.run(instance,show);
    } catch(const std::exception& cause) {
        if(argv) LocalFree(argv);
        if(!options.log.empty()) { std::ofstream out(options.log); out<<cause.what()<<'\n'; }
        if(options.capture.empty()) MessageBoxA(nullptr,cause.what(),"Kinetra Dynamics",MB_ICONERROR|MB_OK);
        return 1;
    }
}
