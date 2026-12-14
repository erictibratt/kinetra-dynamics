#include "desktop_view.hpp"
#include "desktop_shaders.hpp"

#include <GL/gl.h>
#include <chrono>
#include <cstddef>
#include <fstream>
#include <stdexcept>
#include <string>

namespace kinetra::desktop {
namespace {

constexpr GLenum arrayBuffer = 0x8892, staticDraw = 0x88E4, vertex = 0x8B31, fragment = 0x8B30;
constexpr GLenum compileStatus = 0x8B81, linkStatus = 0x8B82, timeElapsed = 0x88BF;
constexpr GLenum queryAvailable = 0x8867, queryResult = 0x8866, texture0 = 0x84C0;
constexpr GLenum framebuffer = 0x8D40, framebufferRead = 0x8CA8, framebufferDraw = 0x8CA9, renderbuffer = 0x8D41;
constexpr GLenum colorAttachment = 0x8CE0, depthAttachment = 0x8D00, complete = 0x8CD5, depth24 = 0x81A6;
constexpr GLenum textureCompareMode = 0x884C, compareRefTexture = 0x884E, textureCompareFunc = 0x884D;
constexpr GLenum red = 0x1903, r32f = 0x822E, clampEdge = 0x812F, maxSamples = 0x8D57;

template <typename T> T glFunction(const char* name) {
    const PROC function = wglGetProcAddress(name);
    const auto address = reinterpret_cast<std::uintptr_t>(function);
    if (address <= 3 || address == static_cast<std::uintptr_t>(-1))
        throw std::runtime_error(std::string("OpenGL entry point unavailable: ") + name);
    return reinterpret_cast<T>(function);
}

#define GL_PROC(result, name, args) decltype(static_cast<result (APIENTRY*) args>(nullptr)) name = glFunction<result (APIENTRY*) args>("gl" #name)
struct GL {
    GL_PROC(void, GenVertexArrays, (GLsizei, GLuint*));
    GL_PROC(void, BindVertexArray, (GLuint));
    GL_PROC(void, DeleteVertexArrays, (GLsizei, const GLuint*));
    GL_PROC(void, GenBuffers, (GLsizei, GLuint*));
    GL_PROC(void, BindBuffer, (GLenum, GLuint));
    GL_PROC(void, BufferData, (GLenum, std::ptrdiff_t, const void*, GLenum));
    GL_PROC(void, DeleteBuffers, (GLsizei, const GLuint*));
    GL_PROC(void, EnableVertexAttribArray, (GLuint));
    GL_PROC(void, VertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*));
    GL_PROC(GLuint, CreateShader, (GLenum));
    GL_PROC(void, ShaderSource, (GLuint, GLsizei, const char* const*, const GLint*));
    GL_PROC(void, CompileShader, (GLuint));
    GL_PROC(void, GetShaderiv, (GLuint, GLenum, GLint*));
    GL_PROC(void, GetShaderInfoLog, (GLuint, GLsizei, GLsizei*, char*));
    GL_PROC(void, DeleteShader, (GLuint));
    GL_PROC(GLuint, CreateProgram, ());
    GL_PROC(void, AttachShader, (GLuint, GLuint));
    GL_PROC(void, LinkProgram, (GLuint));
    GL_PROC(void, GetProgramiv, (GLuint, GLenum, GLint*));
    GL_PROC(void, GetProgramInfoLog, (GLuint, GLsizei, GLsizei*, char*));
    GL_PROC(void, DeleteProgram, (GLuint));
    GL_PROC(void, UseProgram, (GLuint));
    GL_PROC(GLint, GetUniformLocation, (GLuint, const char*));
    GL_PROC(void, UniformMatrix4fv, (GLint, GLsizei, GLboolean, const float*));
    GL_PROC(void, Uniform3f, (GLint, float, float, float));
    GL_PROC(void, Uniform1f, (GLint, float));
    GL_PROC(void, Uniform1i, (GLint, int));
    GL_PROC(void, ActiveTexture, (GLenum));
    GL_PROC(void, GenFramebuffers, (GLsizei, GLuint*));
    GL_PROC(void, BindFramebuffer, (GLenum, GLuint));
    GL_PROC(void, DeleteFramebuffers, (GLsizei, const GLuint*));
    GL_PROC(void, FramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint));
    GL_PROC(GLenum, CheckFramebufferStatus, (GLenum));
    GL_PROC(void, GenRenderbuffers, (GLsizei, GLuint*));
    GL_PROC(void, BindRenderbuffer, (GLenum, GLuint));
    GL_PROC(void, RenderbufferStorageMultisample, (GLenum, GLsizei, GLenum, GLsizei, GLsizei));
    GL_PROC(void, FramebufferRenderbuffer, (GLenum, GLenum, GLenum, GLuint));
    GL_PROC(void, DeleteRenderbuffers, (GLsizei, const GLuint*));
    GL_PROC(void, BlitFramebuffer, (GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum));
    GL_PROC(void, GenQueries, (GLsizei, GLuint*));
    GL_PROC(void, DeleteQueries, (GLsizei, const GLuint*));
    GL_PROC(void, BeginQuery, (GLenum, GLuint));
    GL_PROC(void, EndQuery, (GLenum));
    GL_PROC(void, GetQueryObjectuiv, (GLuint, GLenum, GLuint*));
    GL_PROC(void, GetQueryObjectui64v, (GLuint, GLenum, std::uint64_t*));
};
#undef GL_PROC

struct Vertex { Vec p, n; float s; };
struct Mesh { GLuint vao{}, vbo{}; GLsizei count{}; };
struct Material { Vec color; float metallic, roughness; };
constexpr Material alloy{{0.37f,0.42f,0.48f},0.81f,0.43f};
constexpr Material graphite{{0.065f,0.078f,0.090f},0.45f,0.49f};
constexpr Material machined{{0.61f,0.68f,0.71f},0.91f,0.29f};
constexpr Material exhaustMetal{{0.43f,0.29f,0.21f},0.83f,0.31f};
constexpr Material bronze{{0.51f,0.25f,0.10f},0.79f,0.32f};
constexpr Material coated{{0.042f,0.13f,0.17f},0.58f,0.40f};
constexpr Material selection{{0.05f,0.73f,0.75f},0.55f,0.34f};

struct Uniforms {
    GLint transform, vp, light, eye, base, metal, rough, alpha, mode, shadow, field;
};

struct Object {
    Mesh mesh;
    Mat model;
    Material material;
    float alpha = 1;
    int mode{};
    GLuint field{};
};

struct Duct {
    Mesh mesh;
    GLuint field{};
    PipeLocation place{};
    std::vector<float> data;
    Vec flapCenter{}, flapDirection{};
    float flapRadius{};
};

std::vector<Vertex> roundedBox() {
    std::vector<Vertex> vertices;
    constexpr int divisions = 8;
    for (int face = 0; face < 6; ++face) {
        const Vec n = face == 0 ? Vec{1,0,0} : face == 1 ? Vec{-1,0,0} :
                      face == 2 ? Vec{0,1,0} : face == 3 ? Vec{0,-1,0} :
                      face == 4 ? Vec{0,0,1} : Vec{0,0,-1};
        const Vec u = std::abs(n.x) > 0.1f ? Vec{0,1,0} : Vec{1,0,0};
        const Vec v = cross(n, u);
        const auto point = [=](int i, int j) {
            const auto mapped = [](int coordinate) {
                constexpr std::array<float, 9> offsets{-0.5f,-0.47f,-0.40f,-0.32f,0,0.32f,0.40f,0.47f,0.5f};
                return offsets[coordinate];
            };
            const Vec p = n*0.5f + u*mapped(i) + v*mapped(j);
            const Vec corner{std::clamp(p.x,-0.40f,0.40f),std::clamp(p.y,-0.40f,0.40f),std::clamp(p.z,-0.40f,0.40f)};
            const Vec normal = unit(p-corner);
            return Vertex{corner+normal*0.10f,normal,0};
        };
        for (int i = 0; i < divisions; ++i) {
            for (int j = 0; j < divisions; ++j) {
                const auto a=point(i,j), b=point(i+1,j), c=point(i+1,j+1), d=point(i,j+1);
                vertices.insert(vertices.end(), {a,b,c,a,c,d});
            }
        }
    }
    return vertices;
}

std::vector<Vertex> lathe(const std::vector<std::array<float, 2>>& rings, int sides) {
    std::vector<Vertex> result;
    for (std::size_t ring = 1; ring < rings.size(); ++ring) {
        const auto a = rings[ring-1], b = rings[ring];
        const auto calculate = [&](int i, std::array<float, 2> edge) {
            const float angle = static_cast<float>(2*pi*i/sides);
            const float c = std::cos(angle), s = std::sin(angle);
            return Vertex{{edge[1]*c,edge[0],edge[1]*s},
                          unit({(b[0]-a[0])*c, a[1]-b[1], (b[0]-a[0])*s}),0};
        };
        for (int i = 0; i < sides; ++i) {
            const auto p=calculate(i,a), q=calculate(i,b), r=calculate(i+1,b), s=calculate(i+1,a);
            result.insert(result.end(), {p,q,r,p,r,s});
        }
    }
    return result;
}

Vec bezier(Vec a, Vec b, Vec c, Vec d, float t) {
    const float s = 1 - t;
    return a*(s*s*s)+b*(3*s*s*t)+c*(3*s*t*t)+d*(t*t*t);
}

float throttleX(const EngineConfig& cfg, int branch) {
    if (cfg.intakeBranches()==1) return 0;
    return (branch==0?-1.0f:1.0f)*static_cast<float>(std::max(0.055,cfg.throttleDiameter*0.68));
}

std::vector<Vertex> tube(const Pipe& pipe, Vec a, Vec b, Vec c, Vec d) {
    constexpr int sides = 18, axial = 58, lookupLength = 192;
    std::array<Vec, lookupLength+1> points{};
    std::array<float, lookupLength+1> distance{};
    for (int i = 0; i <= lookupLength; ++i) {
        points[i] = bezier(a,b,c,d,static_cast<float>(i)/lookupLength);
        if (i) distance[i] = distance[i-1] + length(points[i]-points[i-1]);
    }
    std::vector<Vertex> columns;
    for (int j = 0; j <= axial; ++j) {
        const float fraction = static_cast<float>(j) / axial;
        const float target = fraction * distance.back();
        const int hi = std::clamp(static_cast<int>(std::lower_bound(distance.begin(),distance.end(),target)-distance.begin()),1,lookupLength);
        const float blend = (target-distance[hi-1]) / (distance[hi]-distance[hi-1]);
        const Vec center = points[hi-1]+(points[hi]-points[hi-1])*blend;
        const Vec tangent = unit(points[hi]-points[hi-1]);
        const Vec up = std::abs(tangent.y) > 0.92f ? Vec{0,0,1} : Vec{0,1,0};
        const Vec normal = unit(cross(tangent,up)), binormal = unit(cross(tangent,normal));
        const float cell = fraction*pipe.size();
        const int left = std::min(static_cast<int>(cell),pipe.size()-1);
        const float radius = std::sqrt(static_cast<float>(std::lerp(pipe.area(left),pipe.area(left+1),cell-left)/pi));
        for (int i=0; i<sides; ++i) {
            const float angle = static_cast<float>(2*pi*i/sides);
            const Vec radial = normal*std::cos(angle)+binormal*std::sin(angle);
            columns.push_back({center+radial*radius,radial,fraction});
        }
    }
    std::vector<Vertex> result;
    for(int j=0; j<axial; ++j) {
        for(int i=0; i<sides; ++i) {
            const int next=(i+1)%sides;
            result.insert(result.end(),{columns[j*sides+i],columns[j*sides+next],columns[(j+1)*sides+next],
                                        columns[j*sides+i],columns[(j+1)*sides+next],columns[(j+1)*sides+i]});
        }
    }
    return result;
}

float fieldValue(Sample w, View mode) {
    switch (mode) {
    case View::temperature: return (w.temperature-285.0f)/1150.0f;
    case View::velocity: return (w.velocity+100.0f)/300.0f;
    case View::density: return w.density/2.5f;
    case View::pipePressure: return (w.pressure-45000.0f)/115000.0f;
    default: return 0;
    }
}

bool fields(View mode) {
    return mode == View::temperature || mode == View::velocity || mode == View::density || mode == View::pipePressure;
}

} // namespace

struct Renderer::Impl {
    HWND window{};
    HDC dc{};
    HGLRC context{};
    std::unique_ptr<GL> gl;
    GLuint mainProgram{}, depthProgram{}, shadowBuffer{}, shadowMap{}, sceneBuffer{}, resolveBuffer{};
    GLuint msaaColor{}, msaaDepth{}, resolveColor{};
    std::array<std::array<GLuint,3>,4> times{};
    std::array<bool,4> pending{};
    std::array<double,3> passes{};
    Mesh box, bolt, shaft, piston, liner;
    Uniforms scene{}, depth{};
    int width{}, height{}, frame{};
    double gpu{}, cpu{}, resolution{1};
    float yaw=0.76f, pitch=0.45f, radius=1.18f, wantYaw=yaw, wantPitch=pitch, wantRadius=radius;
    Vec target{0,0.13f,-0.095f}, wantTarget=target;
    EngineConfig cfg;
    std::vector<CylinderGeometry> layout;
    std::vector<Duct> ducts;
    std::vector<Object> objects;
    std::string rendererName;

    explicit Impl(HWND handle) : window(handle) {}
    void start();
    ~Impl();
    GLuint program(const char* vs, const char* fs);
    Uniforms uniforms(GLuint id);
    Mesh mesh(const std::vector<Vertex>& vertices);
    void destroy(Mesh value);
    void configureBuffers(int w, int h);
    void renderObjects(const Uniforms& u, bool shadowPass);
    void buildObjects(const Snapshot& snapshot, const ViewSettings& view, double fraction);
    void draw(const Snapshot& snapshot, const ViewSettings& view, double fraction);
};

void Renderer::Impl::start() {
    dc = GetDC(window);
    PIXELFORMATDESCRIPTOR descriptor{};
    descriptor.nSize = sizeof(descriptor);
    descriptor.nVersion = 1;
    descriptor.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    descriptor.iPixelType = PFD_TYPE_RGBA;
    descriptor.cColorBits = 32;
    descriptor.cDepthBits = 24;
    const int format = ChoosePixelFormat(dc, &descriptor);
    if (!format || !SetPixelFormat(dc, format, &descriptor))
        throw std::runtime_error("could not select OpenGL pixel format");
    context = wglCreateContext(dc);
    if (!context || !wglMakeCurrent(dc, context)) throw std::runtime_error("could not start WGL");
    using CreateContext = HGLRC(WINAPI*)(HDC,HGLRC,const int*);
    const auto create = reinterpret_cast<CreateContext>(wglGetProcAddress("wglCreateContextAttribsARB"));
    if (!create) throw std::runtime_error("OpenGL 3.3 or later is required");
    const int attributes46[]{0x2091,4,0x2092,6,0x9126,1,0};
    const int attributes33[]{0x2091,3,0x2092,3,0x9126,1,0};
    HGLRC modern = create(dc,nullptr,attributes46);
    if (!modern) modern = create(dc,nullptr,attributes33);
    if (!modern) throw std::runtime_error("could not create a core OpenGL context");
    wglMakeCurrent(nullptr,nullptr);
    wglDeleteContext(context);
    context = modern;
    if (!wglMakeCurrent(dc,context)) throw std::runtime_error("could not activate the core OpenGL context");
    const auto swapInterval = reinterpret_cast<BOOL(WINAPI*)(int)>(wglGetProcAddress("wglSwapIntervalEXT"));
    if (swapInterval) swapInterval(0);
    rendererName = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    rendererName += " | OpenGL ";
    rendererName += reinterpret_cast<const char*>(glGetString(GL_VERSION));
    gl = std::make_unique<GL>();
    mainProgram = program(vertexShader, fragmentShader);
    depthProgram = program(vertexShader, depthShader);
    scene = uniforms(mainProgram);
    depth = uniforms(depthProgram);
    box = mesh(roundedBox());
    bolt = mesh(lathe({{-0.5f,0},{-0.5f,0.8f},{-0.31f,1},{0.29f,1},{0.5f,0.8f},{0.5f,0}},6));
    shaft = mesh(lathe({{-0.5f,0},{-0.5f,0.87f},{-0.40f,1},{0.40f,1},{0.5f,0.87f},{0.5f,0}},32));
    piston = mesh(lathe({{-0.5f,0},{-0.5f,0.88f},{-0.35f,0.99f},{0.09f,1},{0.12f,0.94f},
                         {0.17f,0.94f},{0.20f,1},{0.28f,1},{0.30f,0.94f},{0.36f,0.94f},
                         {0.39f,1},{0.46f,1},{0.50f,0.92f},{0.50f,0}},48));
    liner = mesh(lathe({{-0.5f,0.92f},{-0.49f,1},{0.47f,1},{0.5f,0.95f},
                         {0.5f,0.89f},{-0.5f,0.89f},{-0.5f,0.92f}},40));
    for(auto& slot:times) gl->GenQueries(static_cast<GLsizei>(slot.size()),slot.data());
    gl->GenFramebuffers(1,&shadowBuffer);
    glGenTextures(1,&shadowMap);
    glBindTexture(GL_TEXTURE_2D,shadowMap);
    glTexImage2D(GL_TEXTURE_2D,0,depth24,1536,1536,0,GL_DEPTH_COMPONENT,GL_UNSIGNED_INT,nullptr);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,clampEdge);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,clampEdge);
    glTexParameteri(GL_TEXTURE_2D,textureCompareMode,compareRefTexture);
    glTexParameteri(GL_TEXTURE_2D,textureCompareFunc,GL_LEQUAL);
    gl->BindFramebuffer(framebuffer,shadowBuffer);
    gl->FramebufferTexture2D(framebuffer,depthAttachment,GL_TEXTURE_2D,shadowMap,0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    if (gl->CheckFramebufferStatus(framebuffer) != complete) throw std::runtime_error("shadow framebuffer incomplete");
    gl->BindFramebuffer(framebuffer,0);
    gl->GenFramebuffers(1,&sceneBuffer);
    gl->GenFramebuffers(1,&resolveBuffer);
    gl->GenRenderbuffers(1,&msaaColor);
    gl->GenRenderbuffers(1,&msaaDepth);
    glGenTextures(1,&resolveColor);
    glEnable(GL_DEPTH_TEST);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

Renderer::Impl::~Impl() {
    if (context) wglMakeCurrent(dc,context);
    if (gl) {
        for (const auto& duct : ducts) { destroy(duct.mesh); glDeleteTextures(1,&duct.field); }
        for (const auto& value : {box,bolt,shaft,piston,liner}) destroy(value);
        gl->DeleteFramebuffers(1,&shadowBuffer);
        gl->DeleteFramebuffers(1,&sceneBuffer);
        gl->DeleteFramebuffers(1,&resolveBuffer);
        gl->DeleteRenderbuffers(1,&msaaColor);
        gl->DeleteRenderbuffers(1,&msaaDepth);
        for(const auto& slot:times) gl->DeleteQueries(static_cast<GLsizei>(slot.size()),slot.data());
        glDeleteTextures(1,&shadowMap);
        glDeleteTextures(1,&resolveColor);
        gl->DeleteProgram(mainProgram);
        gl->DeleteProgram(depthProgram);
    }
    wglMakeCurrent(nullptr,nullptr);
    if (context) wglDeleteContext(context);
    if (dc) ReleaseDC(window,dc);
}

GLuint Renderer::Impl::program(const char* vs, const char* fs) {
    const auto compile = [&](GLenum type,const char* code) {
        const GLuint id=gl->CreateShader(type);
        gl->ShaderSource(id,1,&code,nullptr);
        gl->CompileShader(id);
        GLint ok{};
        gl->GetShaderiv(id,compileStatus,&ok);
        if (!ok) {
            char msg[4096]{};
            gl->GetShaderInfoLog(id,sizeof(msg),nullptr,msg);
            gl->DeleteShader(id);
            throw std::runtime_error(msg);
        }
        return id;
    };
    const GLuint v=compile(vertex,vs), f=compile(fragment,fs);
    const GLuint result=gl->CreateProgram();
    gl->AttachShader(result,v);
    gl->AttachShader(result,f);
    gl->LinkProgram(result);
    gl->DeleteShader(v);
    gl->DeleteShader(f);
    GLint ok{};
    gl->GetProgramiv(result,linkStatus,&ok);
    if (!ok) {
        char msg[4096]{};
        gl->GetProgramInfoLog(result,sizeof(msg),nullptr,msg);
        gl->DeleteProgram(result);
        throw std::runtime_error(msg);
    }
    return result;
}

Uniforms Renderer::Impl::uniforms(GLuint id) {
    const auto u=[&](const char* name) { return gl->GetUniformLocation(id,name); };
    return {u("uModel"),u("uViewProjection"),u("uLightMatrix"),u("uEye"),u("uBase"),u("uMetal"),
            u("uRough"),u("uAlpha"),u("uMode"),u("uShadow"),u("uField")};
}

Mesh Renderer::Impl::mesh(const std::vector<Vertex>& vertices) {
    Mesh result;
    result.count=static_cast<GLsizei>(vertices.size());
    gl->GenVertexArrays(1,&result.vao);
    gl->GenBuffers(1,&result.vbo);
    gl->BindVertexArray(result.vao);
    gl->BindBuffer(arrayBuffer,result.vbo);
    gl->BufferData(arrayBuffer,static_cast<std::ptrdiff_t>(vertices.size()*sizeof(Vertex)),vertices.data(),staticDraw);
    const auto attach=[&](GLuint slot,int values,std::size_t offset) {
        gl->EnableVertexAttribArray(slot);
        gl->VertexAttribPointer(slot,values,GL_FLOAT,GL_FALSE,sizeof(Vertex),reinterpret_cast<void*>(offset));
    };
    attach(0,3,offsetof(Vertex,p));
    attach(1,3,offsetof(Vertex,n));
    attach(2,1,offsetof(Vertex,s));
    return result;
}

void Renderer::Impl::destroy(Mesh value) {
    if (value.vao) gl->DeleteVertexArrays(1,&value.vao);
    if (value.vbo) gl->DeleteBuffers(1,&value.vbo);
}

void Renderer::Impl::configureBuffers(int w,int h) {
    if (w == width && h == height) return;
    width=w;
    height=h;
    GLint supported{};
    glGetIntegerv(maxSamples,&supported);
    gl->BindFramebuffer(framebuffer,sceneBuffer);
    gl->BindRenderbuffer(renderbuffer,msaaColor);
    gl->RenderbufferStorageMultisample(renderbuffer,std::min(supported,4),GL_RGBA8,w,h);
    gl->FramebufferRenderbuffer(framebuffer,colorAttachment,renderbuffer,msaaColor);
    gl->BindRenderbuffer(renderbuffer,msaaDepth);
    gl->RenderbufferStorageMultisample(renderbuffer,std::min(supported,4),depth24,w,h);
    gl->FramebufferRenderbuffer(framebuffer,depthAttachment,renderbuffer,msaaDepth);
    if (gl->CheckFramebufferStatus(framebuffer) != complete) throw std::runtime_error("scene framebuffer incomplete");
    gl->BindFramebuffer(framebuffer,resolveBuffer);
    gl->ActiveTexture(texture0);
    glBindTexture(GL_TEXTURE_2D,resolveColor);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,w,h,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    gl->FramebufferTexture2D(framebuffer,colorAttachment,GL_TEXTURE_2D,resolveColor,0);
    if (gl->CheckFramebufferStatus(framebuffer) != complete) throw std::runtime_error("resolve framebuffer incomplete");
}

void Renderer::Impl::renderObjects(const Uniforms& u, bool shadowPass) {
    const auto renderObject=[&](const Object& object) {
        gl->UniformMatrix4fv(u.transform,1,GL_FALSE,object.model.v.data());
        if (!shadowPass) {
            const auto material=object.material;
            gl->Uniform3f(u.base,material.color.x,material.color.y,material.color.z);
            gl->Uniform1f(u.metal,material.metallic);
            gl->Uniform1f(u.rough,material.roughness);
            gl->Uniform1f(u.alpha,object.alpha);
            gl->Uniform1i(u.mode,object.mode);
            if (object.mode==1) glBindTexture(GL_TEXTURE_1D,object.field);
        }
        gl->BindVertexArray(object.mesh.vao);
        glDrawArrays(GL_TRIANGLES,0,object.mesh.count);
    };
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    for (const auto& object : objects) {
        if (object.alpha>=0.999f && (!shadowPass || object.mode!=2)) renderObject(object);
    }
    if (!shadowPass) {
        glEnable(GL_BLEND);
        glDepthMask(GL_FALSE);
        for (const auto& object : objects) {
            if (object.alpha<0.999f) renderObject(object);
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }
}

void Renderer::Impl::buildObjects(const Snapshot& snapshot, const ViewSettings& view, double fraction) {
    objects.clear();
    const auto put=[&](Mesh shape,Mat mat,Material material,float alpha=1,int mode=0,GLuint field=0) {
        objects.push_back({shape,mat,material,alpha,mode,field});
    };
    const auto cuboid=[&](Vec p,Vec size,Material material,float rotation=0,float alpha=1) {
        put(box,scaleBox(p,size,rotation),material,alpha);
    };
    const auto journal=[&](Vec a,Vec b,float radius,Material material,Mesh shape) {
        put(shape,cylinder(a,b,radius),material);
    };
    const bool exploded=view.mode==View::exploded, exterior=view.mode==View::exterior;
    const bool transparent=view.mode==View::transparent;
    const bool cut=!exterior&&!transparent;
    const double raw=snapshot.state.angle-snapshot.previous.angle;
    const double expected=(snapshot.state.omega+snapshot.previous.omega)*0.5
                         *(snapshot.state.time-snapshot.previous.time);
    const double change=raw+cycle*std::round((expected-raw)/cycle);
    const double angle=snapshot.previous.angle+change*fraction;
    const double intakeOffset=std::lerp(snapshot.previous.intakeCamOffset,snapshot.state.intakeCamOffset,fraction);
    const double exhaustOffset=std::lerp(snapshot.previous.exhaustCamOffset,snapshot.state.exhaustCamOffset,fraction);
    const float shaftRadius=static_cast<float>(cfg.stroke*0.5);
    const float bore=static_cast<float>(cfg.bore);
    const float head=static_cast<float>(cfg.rod+0.5*cfg.stroke+0.037);
    const float startZ=layout.empty() ? -0.15f : static_cast<float>(std::min_element(layout.begin(),layout.end(),[](auto a,auto b){return a.station<b.station;})->station);
    const float endZ=layout.empty() ? 0.15f : static_cast<float>(std::max_element(layout.begin(),layout.end(),[](auto a,auto b){return a.station<b.station;})->station);
    const float centerZ=(endZ+startZ)*0.5f;
    const float blockLength=endZ-startZ+0.11f;
    put(box,scaleBox({0,-0.175f,0},{24,0.012f,24}),{{0.1f,0.1f,0.1f},0,0.9f},1,2);
    if (view.block) {
        const float y=-0.104f-(exploded?0.035f:0);
        cuboid({0,y,centerZ},{0.28f,0.065f,blockLength},graphite);
        cuboid({0,y+0.029f,centerZ},{0.29f,0.012f,blockLength+0.014f},alloy);
        for(int i=0;i<7;++i) {
            const float x=-0.107f+0.035f*i;
            cuboid({x,y-0.032f,centerZ},{0.011f,0.018f,blockLength*0.92f},graphite);
        }
        cuboid({0,-0.008f,centerZ},{0.27f,0.139f,blockLength},alloy,0,transparent?static_cast<float>(view.opacity):(cut?0.14f:1.0f));
    }

    for (int bank=0;bank<2;++bank) {
        auto first=std::find_if(layout.begin(),layout.end(),[&](auto item){return item.bank==bank;});
        if (first==layout.end()) continue;
        const float rotation=static_cast<float>(first->bankAngle);
        const Vec axis{std::sin(rotation),std::cos(rotation),0}, side{axis.y,-axis.x,0};
        const float separation=exploded?0.102f:0;
        const float z0=static_cast<float>(first->station);
        float z1=z0;
        for (const auto& item:layout) if (item.bank==bank) z1=std::max(z1,static_cast<float>(item.station));
        const Vec mid{0,0,(z0+z1)*0.5f};
        const float span=z1-z0+0.099f;
        if(view.block && (exterior||transparent||exploded))
            cuboid(mid+axis*(head*0.57f+separation),{1.27f*bore,0.65f*head,span},alloy,rotation,transparent?static_cast<float>(view.opacity):1);
        if(view.heads) {
            const float alpha=transparent?std::max(0.13f,static_cast<float>(view.opacity)):1;
            const Vec deck=mid+axis*(head+separation);
            cuboid(deck,{bore*1.35f,0.035f,span},alloy,rotation,alpha);
            cuboid(deck-axis*0.019f,{bore*1.38f,0.008f,span+0.006f},machined,rotation,alpha);
            if(exterior||exploded||transparent) {
                cuboid(deck+axis*0.036f,{bore*1.32f,0.056f,span},graphite,rotation,alpha);
                cuboid(deck+axis*0.066f,{bore*1.10f,0.009f,span*0.9f},coated,rotation,alpha);
                for(int fin=-2;fin<=2;++fin)
                    cuboid(deck+axis*0.072f+side*(fin*bore*0.17f),{0.0035f,0.005f,span*0.84f},alloy,rotation,alpha);
            }
        }
        if (view.valves) {
            for(int cam : {-1,1}) {
                const Vec camLine=axis*(head+0.040f+separation)+side*(static_cast<float>(cam)*bore*0.25f);
                journal(camLine+Vec{0,0,z0-0.045f},camLine+Vec{0,0,z1+0.045f},0.009f,bronze,shaft);
                for (const auto& item : layout) {
                    if (item.bank!=bank) continue;
                    const auto timing=cam<0?cfg.intake:cfg.exhaust;
                    const double offset=cam<0?intakeOffset:exhaustOffset;
                    const float phase=static_cast<float>(0.5*(angle-item.phase-offset-(timing.open+timing.close)*0.5*degrees));
                    const Vec eccentric=axis*(0.006f*std::cos(phase))+side*(0.006f*std::sin(phase));
                    const auto station=static_cast<float>(item.station);
                    journal(camLine+eccentric+Vec{0,0,station-0.013f},camLine+eccentric+Vec{0,0,station+0.013f},0.012f,machined,shaft);
                }
            }
        }
    }
    if(view.crank) {
        const float y=exploded?-0.042f:0;
        journal({0,y,startZ-0.13f},{0,y,endZ+0.095f},0.026f,machined,shaft);
        journal({0,y,startZ-0.089f},{0,y,startZ-0.058f},0.119f,graphite,shaft);
        journal({0,y,startZ-0.099f},{0,y,startZ-0.086f},0.124f,machined,shaft);
        for(int tooth=0;tooth<64;++tooth) {
            const float theta=static_cast<float>(angle+2*pi*tooth/64);
            cuboid({std::sin(theta)*0.124f,y+std::cos(theta)*0.124f,startZ-0.095f},
                   {0.005f,0.006f,0.013f},alloy,theta);
        }
        journal({0,y,endZ+0.047f},{0,y,endZ+0.071f},0.061f,graphite,shaft);
        for(int i=0;i<6;++i) {
            const float phi=static_cast<float>(angle+i*pi/3);
            const float x=0.048f*std::sin(phi), v=y+0.048f*std::cos(phi);
            journal({x,v,endZ+0.067f},{x,v,endZ+0.078f},0.007f,machined,bolt);
        }
    }
    for (std::size_t i=0;i<layout.size();++i) {
        const auto& item=layout[i];
        const float rotation=static_cast<float>(item.bankAngle);
        const Vec axis{std::sin(rotation),std::cos(rotation),0}, side{axis.y,-axis.x,0};
        const Vec base{0,0,static_cast<float>(item.station)};
        const double local=angle-item.phase;
        const auto travel=slider(cfg,local);
        const float lift=exploded?0.071f:0;
        const Vec offset=axis*lift;
        const Vec pin=base+axis*static_cast<float>(travel.pinAlongBank)+offset;
        const Vec crank=base+axis*static_cast<float>(travel.journalAlongBank)+side*static_cast<float>(travel.journalAcrossBank);
        const Vec z{0,0,0.017f};
        const bool active=static_cast<int>(i)==view.cylinder;
        Material pistonMaterial=view.mode==View::cylinder&&active?selection:machined;
        if(view.mode==View::cylinderPressure&&i<snapshot.cylinders.size()) {
            const auto p=static_cast<float>(std::clamp(snapshot.cylinders[i].pressure/6500000.0,0.0,1.0));
            pistonMaterial={{0.04f+0.9f*p,0.48f-0.38f*p,0.61f-0.55f*p},0.28f,0.35f};
        }
        if (view.pistons) {
            if (!exterior && (view.mode!=View::cylinder||active)) {
                const Vec sleeve=base+axis*(head-0.062f)+offset;
                put(liner,cylinder(sleeve-axis*0.054f,sleeve+axis*0.054f,bore*0.56f),alloy,
                    transparent?static_cast<float>(view.opacity*0.50):0.14f);
            }
            journal(pin-axis*0.019f,pin+axis*0.024f,bore*0.485f,pistonMaterial,piston);
            journal(pin-z,pin+z,0.009f,bronze,shaft);
            const Vec lower=crank+offset;
            journal(lower,pin,0.012f,active&&view.mode==View::cylinder?selection:alloy,shaft);
            journal(lower-z*0.7f,lower+z*0.7f,0.027f,alloy,liner);
            for(int direction : {-1,1}) {
                const Vec center=lower+side*(0.023f*direction);
                journal(center-z*0.75f,center+z*0.75f,0.0057f,machined,bolt);
            }
        }
        if (view.crank) {
            const Vec throwVector=crank-base;
            const Vec counter=base-throwVector*0.65f;
            journal(crank-z,crank+z,0.021f,machined,shaft);
            for(float sideOfJournal : {-1.0f,1.0f}) {
                const Vec end{0,0,sideOfJournal*0.026f};
                journal(counter+end,crank+end,0.017f,alloy,shaft);
                journal(counter+end-z*0.36f,counter+end+z*0.36f,shaftRadius*0.64f,graphite,shaft);
            }
        }
        if (view.valves) {
            for(int valve=0;valve<4;++valve) {
                const bool intake=valve<2;
                const auto& timing=intake?cfg.intake:cfg.exhaust;
                const double offsetAngle=intake?intakeOffset:exhaustOffset;
                const float displacement=static_cast<float>(valveLift(timing,local-offsetAngle));
                const Vec stem=base+Vec{0,0,(valve%2?1.0f:-1.0f)*bore*0.195f}
                    +axis*(head-0.010f-displacement+(exploded?0.10f:0))
                    +side*((intake?-1.0f:1.0f)*bore*0.19f);
                journal(stem-axis*0.008f,stem+axis*0.008f,static_cast<float>(timing.diameter)*0.5f,
                        intake?machined:exhaustMetal,shaft);
                journal(stem,stem+axis*0.064f,0.0038f,machined,shaft);
                for(int ring=0;ring<4;++ring)
                    journal(stem+axis*(0.039f+ring*0.004f),stem+axis*(0.040f+ring*0.004f),0.008f,graphite,liner);
                journal(stem+axis*0.054f,stem+axis*0.057f,0.010f,bronze,shaft);
            }
        }
    }
    if(view.intake) {
        const float y=exterior?head+0.083f:head+0.026f;
        const float baseY=y+(exploded?0.14f:0);
        const float plenumScale=static_cast<float>(std::cbrt(cfg.plenumVolume/0.004));
        const auto plenum = [&](float x,float width) {
            cuboid({x,baseY,centerZ},{width*plenumScale,0.082f*plenumScale,blockLength*0.86f},coated);
            cuboid({x,baseY+0.040f*plenumScale,centerZ},{0.79f*width*plenumScale,0.016f,blockLength*0.78f},graphite);
            for(int i=-3;i<=3;++i)
                cuboid({x+i*width*0.102f,baseY+0.049f*plenumScale,centerZ},{0.0035f,0.004f,blockLength*0.71f},alloy);
        };
        if (cfg.intakePlenums()==2) {
            for (int branch=0; branch<2; ++branch) plenum(throttleX(cfg,branch),0.065f);
        } else {
            const float width=cfg.intakeBranches()==2 ? 2*throttleX(cfg,1)+0.068f : 0.098f;
            plenum(0,width);
        }
        const float thr=static_cast<float>(cfg.throttleDiameter)*0.5f;
        const float rotation=static_cast<float>(std::acos(1-std::clamp(
            std::lerp(snapshot.previous.throttle,snapshot.state.throttle,fraction),0.0,1.0)));
        for (int branch=0; branch<cfg.intakeBranches(); ++branch) {
            const float x=throttleX(cfg,branch);
            journal({x,baseY,endZ+0.005f},{x,baseY,endZ+0.076f},thr+0.006f,alloy,liner);
            put(shaft,transform({x,baseY,endZ+0.041f},{thr,0,0},
                             {0,0.006f*std::sin(rotation),0.006f*std::cos(rotation)},
                             {0,-thr*std::cos(rotation),thr*std::sin(rotation)}),bronze);
        }
    }
    for (std::size_t i=0;i<ducts.size();++i) {
        auto& duct=ducts[i];
        const bool intake=duct.place.role==PipeRole::intake||duct.place.role==PipeRole::airbox;
        if ((intake&&!view.intake)||(!intake&&!view.exhaust)) continue;
        const auto mat=intake?alloy:exhaustMetal;
        const bool showing=fields(view.mode)&&i<snapshot.pipes.size()&&snapshot.pipes[i].size()==duct.data.size();
        if (showing) {
            for (std::size_t j=0;j<duct.data.size();++j) duct.data[j]=fieldValue(snapshot.pipes[i][j],view.mode);
            gl->ActiveTexture(texture0+1);
            glBindTexture(GL_TEXTURE_1D,duct.field);
            glTexSubImage1D(GL_TEXTURE_1D,0,0,static_cast<GLsizei>(duct.data.size()),red,GL_FLOAT,duct.data.data());
        }
        const float shift=exploded?(intake?0.12f:-0.065f):0;
        put(duct.mesh,scaleBox({0,shift,0},{1,1,1}),static_cast<int>(i)==view.pipe&&!showing?selection:mat,1,
            showing?1:0,duct.field);
        if (duct.flapRadius>0 && !exterior && !showing) {
            const Vec hinge=unit(cross(duct.flapDirection,{0,1,0}));
            const Vec across=cross(hinge,duct.flapDirection);
            const float angle=static_cast<float>(0.5*pi*std::lerp(snapshot.previous.intakeFlapClosure,
                                                                  snapshot.state.intakeFlapClosure,fraction));
            const Vec blade=duct.flapDirection*std::cos(angle)+across*std::sin(angle);
            put(shaft,transform(duct.flapCenter+Vec{0,shift,0},hinge*duct.flapRadius,
                               cross(hinge,blade)*0.003f,blade*duct.flapRadius),bronze);
        }
    }
}

void Renderer::Impl::draw(const Snapshot& snapshot,const ViewSettings& view,double fraction) {
    const auto start=std::chrono::steady_clock::now();
    RECT rect{};
    GetClientRect(window,&rect);
    if (rect.right<2||rect.bottom<2) return;
    configureBuffers(std::max(2,static_cast<int>(rect.right*resolution)),std::max(2,static_cast<int>(rect.bottom*resolution)));
    yaw=std::lerp(yaw,wantYaw,0.18f);
    pitch=std::lerp(pitch,wantPitch,0.18f);
    radius=std::lerp(radius,wantRadius,0.18f);
    target=target+(wantTarget-target)*0.18f;
    const Vec eye=target+Vec{std::sin(yaw)*std::cos(pitch),std::sin(pitch),std::cos(yaw)*std::cos(pitch)}*radius;
    const auto projection=perspective(0.72f,static_cast<float>(width)/height,0.028f,14.0f)*lookAt(eye,target);
    const auto light=ortho(0.96f,0.2f,4.2f)*lookAt({1.21f,1.93f,0.97f},{0,0,-0.14f});
    buildObjects(snapshot,view,std::clamp(fraction,0.0,1.0));
    std::stable_partition(objects.begin(),objects.end(),[](const Object& object){return object.alpha>=0.999f;});
    const auto first=std::find_if(objects.begin(),objects.end(),[](const Object& object){return object.alpha<0.999f;});
    const auto distance=[&](const Object& object) {
        const auto& m=object.model.v;
        const Vec delta=Vec{m[12],m[13],m[14]}-eye;
        return dot(delta,delta);
    };
    std::sort(first,objects.end(),[&](const Object& a,const Object& b){return distance(a)>distance(b);});
    const auto query=static_cast<std::size_t>(frame++%times.size());
    if(pending[query]) {
        GLuint available{};
        gl->GetQueryObjectuiv(times[query].back(),queryAvailable,&available);
        if(available) {
            gpu=0;
            for(std::size_t i=0;i<passes.size();++i) {
                std::uint64_t ns{};
                gl->GetQueryObjectui64v(times[query][i],queryResult,&ns);
                passes[i]=ns*1e-6;
                gpu+=passes[i];
            }
            pending[query]=false;
        }
    }
    const bool measure=!pending[query];
    if(measure) gl->BeginQuery(timeElapsed,times[query][0]);
    gl->BindFramebuffer(framebuffer,shadowBuffer);
    glViewport(0,0,1536,1536);
    glClear(GL_DEPTH_BUFFER_BIT);
    gl->UseProgram(depthProgram);
    gl->UniformMatrix4fv(depth.vp,1,GL_FALSE,light.v.data());
    renderObjects(depth,true);
    if(measure) { gl->EndQuery(timeElapsed); gl->BeginQuery(timeElapsed,times[query][1]); }
    gl->BindFramebuffer(framebuffer,sceneBuffer);
    glViewport(0,0,width,height);
    glClearColor(0.078f,0.105f,0.149f,1);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    gl->UseProgram(mainProgram);
    gl->UniformMatrix4fv(scene.vp,1,GL_FALSE,projection.v.data());
    gl->UniformMatrix4fv(scene.light,1,GL_FALSE,light.v.data());
    gl->Uniform3f(scene.eye,eye.x,eye.y,eye.z);
    gl->ActiveTexture(texture0);
    glBindTexture(GL_TEXTURE_2D,shadowMap);
    gl->Uniform1i(scene.shadow,0);
    gl->ActiveTexture(texture0+1);
    gl->Uniform1i(scene.field,1);
    renderObjects(scene,false);
    if(measure) { gl->EndQuery(timeElapsed); gl->BeginQuery(timeElapsed,times[query][2]); }
    gl->BindFramebuffer(framebufferRead,sceneBuffer);
    gl->BindFramebuffer(framebufferDraw,resolveBuffer);
    gl->BlitFramebuffer(0,0,width,height,0,0,width,height,GL_COLOR_BUFFER_BIT,GL_NEAREST);
    gl->BindFramebuffer(framebufferRead,resolveBuffer);
    gl->BindFramebuffer(framebufferDraw,0);
    gl->BlitFramebuffer(0,0,width,height,0,0,rect.right,rect.bottom,GL_COLOR_BUFFER_BIT,GL_LINEAR);
    if(measure) { gl->EndQuery(timeElapsed); pending[query]=true; }
    SwapBuffers(dc);
    cpu=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
}

Renderer::Renderer(HWND window) : impl_(std::make_unique<Impl>(window)) { impl_->start(); }
Renderer::~Renderer() = default;

void Renderer::rebuild(const Engine& engine) {
    auto& r=*impl_;
    for(const auto& duct:r.ducts) { r.destroy(duct.mesh); glDeleteTextures(1,&duct.field); }
    r.ducts.clear();
    r.cfg=engine.config();
    r.layout=engine.layout();
    const float rear=static_cast<float>(std::min_element(r.layout.begin(),r.layout.end(),[](auto a,auto b){return a.station<b.station;})->station);
    const float front=static_cast<float>(std::max_element(r.layout.begin(),r.layout.end(),[](auto a,auto b){return a.station<b.station;})->station);
    const float height=static_cast<float>(r.cfg.rod+r.cfg.stroke*0.5+0.037);
    for(std::size_t i=0;i<engine.pipes().size();++i) {
        const auto role=engine.locations()[i];
        const auto& pipe=engine.pipes()[i];
        const float l=static_cast<float>(pipe.length());
        const auto bank=role.role==PipeRole::intake||role.role==PipeRole::exhaust?r.layout[role.number].bank:role.number;
        const float sign=bank==0?-1.0f:1.0f;
        Vec a,b,c,d;
        switch(role.role) {
        case PipeRole::intake: {
            const auto item=r.layout[role.number];
            const Vec axis{static_cast<float>(std::sin(item.bankAngle)),static_cast<float>(std::cos(item.bankAngle)),0};
            const float z=static_cast<float>(item.station);
            const float inletX=r.cfg.intakePlenums()==2?throttleX(r.cfg,bank):sign*0.041f;
            a={inletX,height+0.043f,z};
            d=axis*height+Vec{-sign*0.014f,0.012f,z};
            b=a+Vec{sign*l*0.32f,l*0.16f,0.014f};
            c=d+Vec{-sign*l*0.12f,l*0.18f,-0.007f};
            break;
        }
        case PipeRole::exhaust: {
            const auto item=r.layout[role.number];
            const Vec axis{static_cast<float>(std::sin(item.bankAngle)),static_cast<float>(std::cos(item.bankAngle)),0};
            const float z=static_cast<float>(item.station);
            a=axis*height+Vec{sign*0.029f,-0.019f,z};
            b=a+Vec{sign*l*0.38f,-0.013f,0.036f};
            d={sign*0.242f,-0.024f,rear-0.038f};
            c=d+Vec{sign*l*0.17f,-0.064f,0.018f+0.29f*(front-z)};
            break;
        }
        case PipeRole::airbox: {
            const float side=r.cfg.intakeBranches()==2?sign:1.0f;
            a={side*0.29f,height+0.074f,front+0.055f+l*0.46f};
            d={throttleX(r.cfg,bank),height+0.038f,front+0.073f};
            b=a+Vec{side*0.018f,0,-l*0.32f};
            c=d+Vec{side*0.008f,0,l*0.35f};
            break;
        }
        case PipeRole::tailpipe:
            a={sign*0.242f,-0.024f,rear-0.038f};
            b=a+Vec{sign*0.04f,-0.04f,-l*0.17f};
            c=b+Vec{-sign*0.13f,0.015f,-l*0.13f};
            d=a+Vec{-sign*0.038f,-0.075f,-l*0.43f};
            break;
        case PipeRole::resonator:
            a={sign*0.242f,-0.024f,rear-0.040f};
            d=a+Vec{-sign*l*0.52f,l*0.52f,-l*0.12f};
            b=a+Vec{-sign*l*0.24f,0,-l*0.15f};
            c=d-Vec{0,l*0.24f,0};
            break;
        case PipeRole::crossover:
            a={sign*0.242f,-0.024f,rear-0.041f};
            d=r.cfg.crossover==1?Vec{0.242f,-0.024f,rear-0.043f}:Vec{0,-0.064f,rear-0.090f};
            b=a+Vec{-sign*l*0.41f,-0.022f,-0.047f};
            c=d+Vec{sign*l*0.19f,0.006f,-0.043f};
            break;
        }
        Duct duct;
        duct.place=role;
        if (role.role==PipeRole::intake && r.cfg.intakeFlapLoss>0) {
            duct.flapCenter=bezier(a,b,c,d,0.92f);
            duct.flapDirection=unit(bezier(a,b,c,d,0.94f)-bezier(a,b,c,d,0.90f));
            duct.flapRadius=static_cast<float>(r.cfg.intakeDiameter*0.46);
        }
        duct.mesh=r.mesh(tube(pipe,a,b,c,d));
        duct.data.resize(pipe.size());
        glGenTextures(1,&duct.field);
        glBindTexture(GL_TEXTURE_1D,duct.field);
        glTexImage1D(GL_TEXTURE_1D,0,r32f,pipe.size(),0,red,GL_FLOAT,duct.data.data());
        glTexParameteri(GL_TEXTURE_1D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_1D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_1D,GL_TEXTURE_WRAP_S,clampEdge);
        r.ducts.push_back(std::move(duct));
    }
}

void Renderer::orbit(float dx,float dy) { impl_->wantYaw-=dx*0.0075f; impl_->wantPitch=std::clamp(impl_->wantPitch+dy*0.0065f,-0.16f,1.46f); }
void Renderer::pan(float dx,float dy) {
    const float yaw=impl_->wantYaw;
    impl_->wantTarget=impl_->wantTarget+Vec{-dx*std::cos(yaw),dy,dx*std::sin(yaw)}*(impl_->wantRadius*0.0016f);
}
void Renderer::zoom(float ticks) { impl_->wantRadius=std::clamp(impl_->wantRadius*std::exp(-ticks*0.105f),0.25f,5.5f); }
void Renderer::home() { impl_->wantRadius=1.18f; impl_->wantYaw=0.76f; impl_->wantPitch=0.45f; impl_->wantTarget={0,0.13f,-0.095f}; }
void Renderer::setResolution(double scale) { impl_->resolution=std::clamp(scale,0.5,1.5); }
void Renderer::draw(const Snapshot& snapshot,const ViewSettings& settings,double fraction) { impl_->draw(snapshot,settings,fraction); }
double Renderer::gpuMs() const { return impl_->gpu; }
std::array<double,3> Renderer::gpuPassMs() const { return impl_->passes; }
double Renderer::cpuMs() const { return impl_->cpu; }
const char* Renderer::driver() const { return impl_->rendererName.c_str(); }

bool Renderer::capture(const std::filesystem::path& path) const {
    const auto& r=*impl_;
    if(r.width<2||r.height<2) return false;
    BITMAPFILEHEADER file{};
    BITMAPINFOHEADER info{};
    file.bfType=0x4D42;
    file.bfOffBits=sizeof(file)+sizeof(info);
    info.biSize=sizeof(info);
    info.biWidth=r.width;
    info.biHeight=r.height;
    info.biPlanes=1;
    info.biBitCount=24;
    info.biSizeImage=static_cast<DWORD>(((r.width*3+3)&~3)*r.height);
    file.bfSize=file.bfOffBits+info.biSizeImage;
    std::vector<char> pixels(info.biSizeImage);
    r.gl->BindFramebuffer(framebufferRead,r.resolveBuffer);
    glReadBuffer(colorAttachment);
    glReadPixels(0,0,r.width,r.height,0x80E0,GL_UNSIGNED_BYTE,pixels.data());
    std::ofstream out(path,std::ios::binary);
    out.write(reinterpret_cast<const char*>(&file),sizeof(file));
    out.write(reinterpret_cast<const char*>(&info),sizeof(info));
    out.write(pixels.data(),static_cast<std::streamsize>(pixels.size()));
    return static_cast<bool>(out);
}

} // namespace kinetra::desktop
