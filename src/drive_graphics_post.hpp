#pragma once
// HDR scene target + screen-space post pipeline for the 3D drive renderer.
// Included inside the drive desktop translation unit after the math types,
// GL3 loader and M4 helpers. All shaders are original procedural GLSL; no
// external textures or assets are used. Every stage degrades gracefully:
// PostFx::initialize() reports failure instead of throwing so Renderer can
// fall back to its direct forward output path.

enum class GraphicsQuality { low, medium, high, ultra };

struct GraphicsQualitySettings {
    const char* name;
    float renderScale;
    bool ssao;
    int ssaoSamples;
    float aoRadius;
    float aoStrength;
    bool bloom;
    float bloomThreshold;
    float bloomStrength;
    bool farShadows;
    int shadowSize;
    int nearPcfRadius;
    int farPcfRadius;
    float sharpen;
    float vignette;
    float exposure;
    float saturation;
};

inline GraphicsQualitySettings graphicsQualitySettings(GraphicsQuality quality) {
    switch (quality) {
    case GraphicsQuality::low:
        return {"low", 1.0f, false, 8, 0.40f, 0.0f, false, 1.00f, 0.0f, false, 1024, 1, 0,
                0.0f, 0.0f, 0.88f, 1.02f};
    case GraphicsQuality::medium:
        return {"medium", 1.25f, true, 8, 0.40f, 0.68f, true, 1.02f, 0.14f, true, 2048, 1, 1,
                0.05f, 0.08f, 0.88f, 1.04f};
    case GraphicsQuality::ultra:
        return {"ultra", 2.0f, true, 24, 0.36f, 0.88f, true, 0.94f, 0.23f, true, 4096, 2, 2,
                0.15f, 0.14f, 0.88f, 1.07f};
    case GraphicsQuality::high:
    default:
        return {"high", 1.5f, true, 16, 0.38f, 0.82f, true, 0.98f, 0.20f, true, 2048, 2, 1,
                0.12f, 0.12f, 0.88f, 1.05f};
    }
}

inline bool parseGraphicsQuality(std::string text, GraphicsQuality& quality) {
    for (char& ch : text) if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
    if (text == "low") { quality = GraphicsQuality::low; return true; }
    if (text == "medium" || text == "med") { quality = GraphicsQuality::medium; return true; }
    if (text == "high") { quality = GraphicsQuality::high; return true; }
    if (text == "ultra") { quality = GraphicsQuality::ultra; return true; }
    return false;
}

// General 4x4 inverse (Gauss-Jordan with partial pivoting) used to recover
// view-space positions from sampled depth in the SSAO pass.
inline M4 invertM4(const M4& m) {
    double a[4][8] = {};
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) a[row][col] = m.m[col * 4 + row];
        a[row][4 + row] = 1.0;
    }
    for (int col = 0; col < 4; ++col) {
        int pivot = col;
        double best = std::abs(a[col][col]);
        for (int row = col + 1; row < 4; ++row) {
            const double value = std::abs(a[row][col]);
            if (value > best) { best = value; pivot = row; }
        }
        if (best < 1e-20) return M4::identity();
        if (pivot != col) for (int k = 0; k < 8; ++k) std::swap(a[col][k], a[pivot][k]);
        const double invPivot = 1.0 / a[col][col];
        for (int k = 0; k < 8; ++k) a[col][k] *= invPivot;
        for (int row = 0; row < 4; ++row) {
            if (row == col) continue;
            const double factor = a[row][col];
            if (factor == 0.0) continue;
            for (int k = 0; k < 8; ++k) a[row][k] -= factor * a[col][k];
        }
    }
    M4 result;
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            result.m[col * 4 + row] = static_cast<float>(a[row][4 + col]);
    return result;
}

inline const char* postVertexShader = R"GLSL(#version 330 core
out vec2 vUv;
void main() {
    vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
    vUv = p * 0.5 + 0.5;
    gl_Position = vec4(p, 0.0, 1.0);
}
)GLSL";

inline const char* ssaoFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform sampler2D uDepth;
uniform mat4 uProjection;
uniform mat4 uInvProjection;
uniform float uRadius;
uniform float uBias;
uniform int uSamples;
out vec4 frag;
void main() {
    float rawDepth = texture(uDepth, vUv).r;
    if (rawDepth >= 0.99995) { frag = vec4(1.0); return; }
    vec4 clip = uInvProjection * vec4(vUv * 2.0 - 1.0, rawDepth * 2.0 - 1.0, 1.0);
    vec3 p = clip.xyz / clip.w;
    vec3 n = normalize(cross(dFdx(p), dFdy(p)));
    if (dot(n, p) > 0.0) n = -n;
    vec3 up = abs(n.z) < 0.95 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
    vec3 tangent = normalize(cross(up, n));
    vec3 bitangent = cross(n, tangent);
    float rot = fract(52.9829189 * fract(0.06711056 * gl_FragCoord.x + 0.00583715 * gl_FragCoord.y)) * 6.2831853;
    float cr = cos(rot), sr = sin(rot);
    vec3 tx = tangent * cr + bitangent * sr;
    vec3 ty = -tangent * sr + bitangent * cr;
    int count = clamp(uSamples, 1, 24);
    float occ = 0.0;
    float total = 0.0;
    for (int i = 0; i < 24; ++i) {
        if (i >= count) break;
        float fi = float(i);
        float r = sqrt((fi + 0.5) / float(count));
        float angle = fi * 2.39996323;
        float z = sqrt(max(0.0, 1.0 - r * r));
        vec3 dir = tx * (cos(angle) * r * 0.92) + ty * (sin(angle) * r * 0.92) + n * (z * 0.92 + 0.08);
        dir = normalize(dir);
        float weight = mix(0.22, 1.0, r);
        vec3 samplePos = p + dir * (uRadius * weight);
        vec4 offset = uProjection * vec4(samplePos, 1.0);
        if (offset.w <= 0.0001) continue;
        vec2 suv = offset.xy / offset.w * 0.5 + 0.5;
        if (suv.x < 0.0 || suv.x > 1.0 || suv.y < 0.0 || suv.y > 1.0) continue;
        float sampleRaw = texture(uDepth, suv).r;
        if (sampleRaw >= 0.99995) continue;
        vec4 sclip = uInvProjection * vec4(suv * 2.0 - 1.0, sampleRaw * 2.0 - 1.0, 1.0);
        vec3 sp = sclip.xyz / sclip.w;
        float range = smoothstep(0.0, 1.0, uRadius / max(abs(p.z - sp.z), 0.0001));
        float occluded = (sp.z >= samplePos.z + uBias) ? 1.0 : 0.0;
        occ += occluded * range * weight;
        total += weight;
    }
    float ao = 1.0 - clamp(occ / max(total, 0.0001), 0.0, 1.0);
    frag = vec4(ao, ao, ao, 1.0);
}
)GLSL";

inline const char* ssaoBlurFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform sampler2D uAo;
uniform sampler2D uDepth;
uniform vec2 uTexel;
uniform float uNear;
uniform float uFar;
out vec4 frag;
float linearDepth(float d) {
    float z = d * 2.0 - 1.0;
    return (2.0 * uNear * uFar) / (uFar + uNear - z * (uFar - uNear));
}
void main() {
    float centerD = linearDepth(texture(uDepth, vUv).r);
    float sum = 0.0;
    float weightSum = 0.0;
    for (int y = -2; y <= 2; ++y) {
        for (int x = -2; x <= 2; ++x) {
            vec2 uv = vUv + vec2(float(x), float(y)) * uTexel;
            float ao = texture(uAo, uv).r;
            float d = linearDepth(texture(uDepth, uv).r);
            float spatial = exp(-float(x * x + y * y) * 0.18);
            float depthW = exp(-abs(d - centerD) * 4.0);
            float w = spatial * depthW;
            sum += ao * w;
            weightSum += w;
        }
    }
    float ao = sum / max(weightSum, 0.0001);
    frag = vec4(ao, ao, ao, 1.0);
}
)GLSL";

inline const char* bloomBrightFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform sampler2D uInput;
uniform vec2 uTexel;
uniform float uThreshold;
uniform float uKnee;
out vec4 frag;
void main() {
    vec3 c = texture(uInput, vUv + uTexel * vec2(-0.5, -0.5)).rgb;
    c += texture(uInput, vUv + uTexel * vec2(0.5, -0.5)).rgb;
    c += texture(uInput, vUv + uTexel * vec2(-0.5, 0.5)).rgb;
    c += texture(uInput, vUv + uTexel * vec2(0.5, 0.5)).rgb;
    c *= 0.25;
    float brightness = max(c.r, max(c.g, c.b));
    float soft = clamp(brightness - uThreshold + uKnee, 0.0, 2.0 * uKnee);
    soft = soft * soft / (4.0 * uKnee + 0.0001);
    float contribution = max(soft, brightness - uThreshold) / max(brightness, 0.0001);
    frag = vec4(c * max(contribution, 0.0), 1.0);
}
)GLSL";

inline const char* bloomDownsampleFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform sampler2D uInput;
uniform vec2 uTexel;
out vec4 frag;
void main() {
    vec3 c = texture(uInput, vUv + uTexel * vec2(-0.5, -0.5)).rgb;
    c += texture(uInput, vUv + uTexel * vec2(0.5, -0.5)).rgb;
    c += texture(uInput, vUv + uTexel * vec2(-0.5, 0.5)).rgb;
    c += texture(uInput, vUv + uTexel * vec2(0.5, 0.5)).rgb;
    frag = vec4(c * 0.25, 1.0);
}
)GLSL";

inline const char* bloomBlurFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform sampler2D uInput;
uniform vec2 uTexel;
uniform vec2 uDirection;
out vec4 frag;
void main() {
    vec2 offset = uDirection * uTexel;
    vec3 c = texture(uInput, vUv).rgb * 0.227027;
    c += (texture(uInput, vUv + offset).rgb + texture(uInput, vUv - offset).rgb) * 0.1945946;
    c += (texture(uInput, vUv + offset * 2.0).rgb + texture(uInput, vUv - offset * 2.0).rgb) * 0.1216216;
    c += (texture(uInput, vUv + offset * 3.0).rgb + texture(uInput, vUv - offset * 3.0).rgb) * 0.054054;
    c += (texture(uInput, vUv + offset * 4.0).rgb + texture(uInput, vUv - offset * 4.0).rgb) * 0.016216;
    frag = vec4(c, 1.0);
}
)GLSL";

inline const char* compositeFragmentShader = R"GLSL(#version 330 core
in vec2 vUv;
uniform sampler2D uScene;
uniform sampler2D uAo;
uniform sampler2D uBloomHalf;
uniform sampler2D uBloomQuarter;
uniform vec2 uSceneTexel;
uniform float uExposure;
uniform float uVignette;
uniform float uSharpen;
uniform float uSaturation;
uniform float uBloomStrength;
uniform float uAoStrength;
uniform int uUseAo;
uniform int uUseBloom;
uniform int uUseSharpen;
out vec4 frag;
vec3 aces(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}
vec3 srgb(vec3 x) {
    return mix(12.92 * x, 1.055 * pow(max(x, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), x));
}
void main() {
    vec3 hdr = texture(uScene, vUv).rgb;
    if (uUseSharpen != 0) {
        vec3 blur = texture(uScene, vUv + vec2(uSceneTexel.x, 0.0)).rgb
                  + texture(uScene, vUv - vec2(uSceneTexel.x, 0.0)).rgb
                  + texture(uScene, vUv + vec2(0.0, uSceneTexel.y)).rgb
                  + texture(uScene, vUv - vec2(0.0, uSceneTexel.y)).rgb;
        blur *= 0.25;
        hdr = max(hdr + (hdr - blur) * uSharpen, vec3(0.0));
    }
    if (uUseAo != 0) {
        float ao = texture(uAo, vUv).r;
        hdr *= mix(1.0, ao, uAoStrength);
    }
    if (uUseBloom != 0) {
        vec3 bloom = texture(uBloomHalf, vUv).rgb * 0.62 + texture(uBloomQuarter, vUv).rgb * 0.55;
        hdr += bloom * uBloomStrength;
    }
    vec3 col = aces(max(hdr, vec3(0.0)) * uExposure);
    float lum = dot(col, vec3(0.2126, 0.7152, 0.0722));
    col = mix(vec3(lum), col, uSaturation);
    float shadowLift = (1.0 - smoothstep(0.0, 0.55, lum)) * 0.012;
    col += vec3(-0.004, 0.006, 0.016) * shadowLift * 4.0;
    col += vec3(0.020, 0.010, -0.012) * smoothstep(0.5, 1.0, lum) * 0.6;
    vec2 q = vUv * 2.0 - 1.0;
    float vignette = smoothstep(0.55, 1.4, length(vec2(q.x * 0.95, q.y)));
    col *= mix(1.0, 1.0 - uVignette, vignette);
    frag = vec4(srgb(clamp(col, 0.0, 1.0)), 1.0);
}
)GLSL";

class PostFx {
public:
    struct Target {
        GLuint fbo{}, tex{}, depth{};
        int width{}, height{};
    };

    PostFx() = default;
    PostFx(const PostFx&) = delete;
    PostFx& operator=(const PostFx&) = delete;

    bool initialize(GL3* gl, GraphicsQualitySettings settings, std::string& error) {
        gl_ = gl;
        settings_ = settings;
        error_.clear();
        gl_->GenVertexArrays(1, &vao_);
        auto build = [&](const char* fragment, GLuint& program) {
            if (!program) program = link(postVertexShader, fragment);
            if (!program) { if (error_.empty()) error_ = "post shader link failed"; return false; }
            return true;
        };
        ok_ = build(compositeFragmentShader, composite_);
        if (settings_.ssao) ok_ = build(ssaoFragmentShader, ssao_) && build(ssaoBlurFragmentShader, ssaoBlur_) && ok_;
        if (settings_.bloom) {
            ok_ = build(bloomBrightFragmentShader, bloomBright_) && build(bloomDownsampleFragmentShader, bloomDownsample_)
                && build(bloomBlurFragmentShader, bloomBlur_) && ok_;
        }
        if (!ok_) {
            error = error_.empty() ? "post pipeline initialization failed" : error_;
            destroy();
            return false;
        }
        uCompScene_ = gl_->GetUniformLocation(composite_, "uScene");
        uCompAo_ = gl_->GetUniformLocation(composite_, "uAo");
        uCompBloomHalf_ = gl_->GetUniformLocation(composite_, "uBloomHalf");
        uCompBloomQuarter_ = gl_->GetUniformLocation(composite_, "uBloomQuarter");
        uCompTexel_ = gl_->GetUniformLocation(composite_, "uSceneTexel");
        uCompExposure_ = gl_->GetUniformLocation(composite_, "uExposure");
        uCompVignette_ = gl_->GetUniformLocation(composite_, "uVignette");
        uCompSharpen_ = gl_->GetUniformLocation(composite_, "uSharpen");
        uCompSaturation_ = gl_->GetUniformLocation(composite_, "uSaturation");
        uCompBloomStrength_ = gl_->GetUniformLocation(composite_, "uBloomStrength");
        uCompAoStrength_ = gl_->GetUniformLocation(composite_, "uAoStrength");
        uCompUseAo_ = gl_->GetUniformLocation(composite_, "uUseAo");
        uCompUseBloom_ = gl_->GetUniformLocation(composite_, "uUseBloom");
        uCompUseSharpen_ = gl_->GetUniformLocation(composite_, "uUseSharpen");
        if (settings_.ssao) {
            uSsaoDepth_ = gl_->GetUniformLocation(ssao_, "uDepth");
            uSsaoProjection_ = gl_->GetUniformLocation(ssao_, "uProjection");
            uSsaoInvProjection_ = gl_->GetUniformLocation(ssao_, "uInvProjection");
            uSsaoRadius_ = gl_->GetUniformLocation(ssao_, "uRadius");
            uSsaoBias_ = gl_->GetUniformLocation(ssao_, "uBias");
            uSsaoSamples_ = gl_->GetUniformLocation(ssao_, "uSamples");
            uBlurAo_ = gl_->GetUniformLocation(ssaoBlur_, "uAo");
            uBlurDepth_ = gl_->GetUniformLocation(ssaoBlur_, "uDepth");
            uBlurTexel_ = gl_->GetUniformLocation(ssaoBlur_, "uTexel");
            uBlurNear_ = gl_->GetUniformLocation(ssaoBlur_, "uNear");
            uBlurFar_ = gl_->GetUniformLocation(ssaoBlur_, "uFar");
        }
        if (settings_.bloom) {
            uBrightInput_ = gl_->GetUniformLocation(bloomBright_, "uInput");
            uBrightTexel_ = gl_->GetUniformLocation(bloomBright_, "uTexel");
            uBrightThreshold_ = gl_->GetUniformLocation(bloomBright_, "uThreshold");
            uBrightKnee_ = gl_->GetUniformLocation(bloomBright_, "uKnee");
            uDownInput_ = gl_->GetUniformLocation(bloomDownsample_, "uInput");
            uDownTexel_ = gl_->GetUniformLocation(bloomDownsample_, "uTexel");
            uBloomBlurInput_ = gl_->GetUniformLocation(bloomBlur_, "uInput");
            uBloomBlurTexel_ = gl_->GetUniformLocation(bloomBlur_, "uTexel");
            uBloomBlurDirection_ = gl_->GetUniformLocation(bloomBlur_, "uDirection");
        }
        return true;
    }

    void resize(int width, int height) {
        width = std::max(1, width);
        height = std::max(32, height);
        if (width == width_ && height == height_) return;
        width_ = width;
        height_ = height;
        destroyTargets();
    }

    bool ready() const { return ok_ && scene_.fbo != 0; }
    bool enabled() const { return ok_; }
    int sceneWidth() const { return sceneW_; }
    int sceneHeight() const { return sceneH_; }
    GLuint sceneFbo() const { return scene_.fbo; }
    GLuint sceneDepthTexture() const { return scene_.depth; }
    const std::string& errorText() const { return error_; }

    void ensureTargets() {
        if (!ok_) return;
        if (scene_.fbo != 0 && cachedW_ == width_ && cachedH_ == height_) return;
        destroyTargets();
        cachedW_ = width_;
        cachedH_ = height_;
        sceneW_ = std::max(2, static_cast<int>(std::lround(width_ * settings_.renderScale)));
        sceneH_ = std::max(2, static_cast<int>(std::lround(height_ * settings_.renderScale)));
        halfW_ = std::max(1, sceneW_ / 2);
        halfH_ = std::max(1, sceneH_ / 2);
        quarterW_ = std::max(1, sceneW_ / 4);
        quarterH_ = std::max(1, sceneH_ / 4);
        bool good = createTarget(scene_, sceneW_, sceneH_, GL_RGBA16F, GL_RGBA, GL_FLOAT, true);
        if (good && settings_.ssao) {
            good = createTarget(aoA_, halfW_, halfH_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, false)
                && createTarget(aoB_, halfW_, halfH_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, false);
        }
        if (good && settings_.bloom) {
            good = createTarget(bloomHalfA_, halfW_, halfH_, GL_RGBA16F, GL_RGBA, GL_FLOAT, false)
                && createTarget(bloomHalfB_, halfW_, halfH_, GL_RGBA16F, GL_RGBA, GL_FLOAT, false)
                && createTarget(bloomQuarterA_, quarterW_, quarterH_, GL_RGBA16F, GL_RGBA, GL_FLOAT, false)
                && createTarget(bloomQuarterB_, quarterW_, quarterH_, GL_RGBA16F, GL_RGBA, GL_FLOAT, false);
        }
        if (!good) {
            destroyTargets();
            ok_ = false;
            error_ = "post render target incomplete";
        }
    }

    double profileSsaoMs{}, profileBloomMs{}, profileCompositeMs{};

    void execute(int displayWidth, int displayHeight, const M4& projection, const M4& invProjection,
                 float nearPlane, float farPlane) {
        const auto now = [] { return Clock::now(); };
        gl_->BindVertexArray(vao_);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);
        glDepthMask(GL_FALSE);

        if (settings_.ssao) {
            const auto t0 = now();
            bindTarget(aoA_);
            glViewport(0, 0, halfW_, halfH_);
            gl_->UseProgram(ssao_);
            gl_->ActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, scene_.depth);
            gl_->Uniform1i(uSsaoDepth_, 0);
            gl_->UniformMatrix4fv(uSsaoProjection_, 1, GL_FALSE, projection.m);
            gl_->UniformMatrix4fv(uSsaoInvProjection_, 1, GL_FALSE, invProjection.m);
            gl_->Uniform1f(uSsaoRadius_, settings_.aoRadius);
            gl_->Uniform1f(uSsaoBias_, 0.014f);
            gl_->Uniform1i(uSsaoSamples_, settings_.ssaoSamples);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            bindTarget(aoB_);
            gl_->UseProgram(ssaoBlur_);
            gl_->ActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, scene_.depth);
            gl_->ActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, aoA_.tex);
            gl_->Uniform1i(uBlurAo_, 0);
            gl_->Uniform1i(uBlurDepth_, 1);
            gl_->Uniform2f(uBlurTexel_, 1.0f / static_cast<float>(halfW_), 1.0f / static_cast<float>(halfH_));
            gl_->Uniform1f(uBlurNear_, nearPlane);
            gl_->Uniform1f(uBlurFar_, farPlane);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            gl_->ActiveTexture(GL_TEXTURE0);
            profileSsaoMs = std::chrono::duration<double>(now() - t0).count() * 1000.0;
        }

        if (settings_.bloom) {
            const auto t0 = now();
            // Bright extraction and downsample to half resolution.
            bindTarget(bloomHalfA_);
            glViewport(0, 0, halfW_, halfH_);
            gl_->UseProgram(bloomBright_);
            gl_->ActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, scene_.tex);
            gl_->Uniform1i(uBrightInput_, 0);
            gl_->Uniform2f(uBrightTexel_, 1.0f / static_cast<float>(sceneW_), 1.0f / static_cast<float>(sceneH_));
            gl_->Uniform1f(uBrightThreshold_, settings_.bloomThreshold);
            gl_->Uniform1f(uBrightKnee_, std::max(0.05f, settings_.bloomThreshold * 0.35f));
            glDrawArrays(GL_TRIANGLES, 0, 3);

            // Separable Gaussian blur at half resolution.
            gl_->UseProgram(bloomBlur_);
            gl_->Uniform1i(uBloomBlurInput_, 0);
            gl_->Uniform2f(uBloomBlurTexel_, 1.0f / static_cast<float>(halfW_), 1.0f / static_cast<float>(halfH_));
            bindTarget(bloomHalfB_);
            glBindTexture(GL_TEXTURE_2D, bloomHalfA_.tex);
            gl_->Uniform2f(uBloomBlurDirection_, 1.0f, 0.0f);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            bindTarget(bloomHalfA_);
            glBindTexture(GL_TEXTURE_2D, bloomHalfB_.tex);
            gl_->Uniform2f(uBloomBlurDirection_, 0.0f, 1.0f);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            // Quarter-resolution wide bloom.
            bindTarget(bloomQuarterA_);
            glViewport(0, 0, quarterW_, quarterH_);
            gl_->UseProgram(bloomDownsample_);
            gl_->ActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, bloomHalfA_.tex);
            gl_->Uniform1i(uDownInput_, 0);
            gl_->Uniform2f(uDownTexel_, 1.0f / static_cast<float>(halfW_), 1.0f / static_cast<float>(halfH_));
            glDrawArrays(GL_TRIANGLES, 0, 3);
            gl_->UseProgram(bloomBlur_);
            gl_->Uniform1i(uBloomBlurInput_, 0);
            gl_->Uniform2f(uBloomBlurTexel_, 1.0f / static_cast<float>(quarterW_), 1.0f / static_cast<float>(quarterH_));
            bindTarget(bloomQuarterB_);
            glBindTexture(GL_TEXTURE_2D, bloomQuarterA_.tex);
            gl_->Uniform2f(uBloomBlurDirection_, 1.0f, 0.0f);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            bindTarget(bloomQuarterA_);
            glBindTexture(GL_TEXTURE_2D, bloomQuarterB_.tex);
            gl_->Uniform2f(uBloomBlurDirection_, 0.0f, 1.0f);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            profileBloomMs = std::chrono::duration<double>(now() - t0).count() * 1000.0;
        }

        const auto t0 = now();
        gl_->BindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, displayWidth, displayHeight);
        gl_->UseProgram(composite_);
        gl_->ActiveTexture(GL_TEXTURE3);
        glBindTexture(GL_TEXTURE_2D, settings_.bloom ? bloomQuarterA_.tex : scene_.tex);
        gl_->ActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, settings_.bloom ? bloomHalfA_.tex : scene_.tex);
        gl_->ActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, settings_.ssao ? aoB_.tex : scene_.tex);
        gl_->ActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, scene_.tex);
        gl_->Uniform1i(uCompScene_, 0);
        gl_->Uniform1i(uCompAo_, 1);
        gl_->Uniform1i(uCompBloomHalf_, 2);
        gl_->Uniform1i(uCompBloomQuarter_, 3);
        gl_->Uniform2f(uCompTexel_, 1.0f / static_cast<float>(sceneW_), 1.0f / static_cast<float>(sceneH_));
        gl_->Uniform1f(uCompExposure_, settings_.exposure);
        gl_->Uniform1f(uCompVignette_, settings_.vignette);
        gl_->Uniform1f(uCompSharpen_, settings_.sharpen);
        gl_->Uniform1f(uCompSaturation_, settings_.saturation);
        gl_->Uniform1f(uCompBloomStrength_, settings_.bloomStrength);
        gl_->Uniform1f(uCompAoStrength_, settings_.aoStrength);
        gl_->Uniform1i(uCompUseAo_, settings_.ssao ? 1 : 0);
        gl_->Uniform1i(uCompUseBloom_, settings_.bloom ? 1 : 0);
        gl_->Uniform1i(uCompUseSharpen_, settings_.sharpen > 0.001f ? 1 : 0);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        gl_->BindVertexArray(0);
        profileCompositeMs = std::chrono::duration<double>(now() - t0).count() * 1000.0;
    }

    void destroy() {
        destroyTargets();
        if (!gl_) return;
        for (GLuint program : {composite_, ssao_, ssaoBlur_, bloomBright_, bloomDownsample_, bloomBlur_})
            if (program) gl_->DeleteProgram(program);
        if (vao_) gl_->DeleteVertexArrays(1, &vao_);
        composite_ = ssao_ = ssaoBlur_ = bloomBright_ = bloomDownsample_ = bloomBlur_ = 0;
        vao_ = 0;
        ok_ = false;
    }

private:
    GLuint link(const char* vertexSource, const char* fragmentSource) {
        auto compile = [&](GLenum type, const char* source) -> GLuint {
            const GLuint shader = gl_->CreateShader(type);
            gl_->ShaderSource(shader, 1, &source, nullptr);
            gl_->CompileShader(shader);
            GLint ok{};
            gl_->GetShaderiv(shader, GL_COMPILE_STATUS, &ok);
            if (!ok) {
                char log[2048]{};
                gl_->GetShaderInfoLog(shader, static_cast<GLsizei>(sizeof(log)), nullptr, log);
                error_ = std::string("post shader compile failed: ") + log;
                gl_->DeleteShader(shader);
                return 0;
            }
            return shader;
        };
        const GLuint v = compile(GL_VERTEX_SHADER, vertexSource);
        if (!v) return 0;
        const GLuint f = compile(GL_FRAGMENT_SHADER, fragmentSource);
        if (!f) { gl_->DeleteShader(v); return 0; }
        const GLuint program = gl_->CreateProgram();
        gl_->AttachShader(program, v);
        gl_->AttachShader(program, f);
        gl_->LinkProgram(program);
        GLint ok{};
        gl_->GetProgramiv(program, GL_LINK_STATUS, &ok);
        gl_->DeleteShader(v);
        gl_->DeleteShader(f);
        if (!ok) {
            char log[2048]{};
            gl_->GetProgramInfoLog(program, static_cast<GLsizei>(sizeof(log)), nullptr, log);
            error_ = std::string("post shader link failed: ") + log;
            gl_->DeleteProgram(program);
            return 0;
        }
        return program;
    }

    bool createTarget(Target& target, int w, int h, GLenum internalFormat, GLenum format, GLenum type, bool withDepth) {
        target.width = w;
        target.height = h;
        glGenTextures(1, &target.tex);
        glBindTexture(GL_TEXTURE_2D, target.tex);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(internalFormat), w, h, 0, format, type, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        if (withDepth) {
            glGenTextures(1, &target.depth);
            glBindTexture(GL_TEXTURE_2D, target.depth);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, w, h, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        }
        gl_->GenFramebuffers(1, &target.fbo);
        gl_->BindFramebuffer(GL_FRAMEBUFFER, target.fbo);
        gl_->FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, target.tex, 0);
        if (withDepth) gl_->FramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, target.depth, 0);
        glDrawBuffer(GL_COLOR_ATTACHMENT0);
        if (gl_->CheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            gl_->BindFramebuffer(GL_FRAMEBUFFER, 0);
            return false;
        }
        gl_->BindFramebuffer(GL_FRAMEBUFFER, 0);
        return true;
    }

    void bindTarget(const Target& target) {
        gl_->BindFramebuffer(GL_FRAMEBUFFER, target.fbo);
        glViewport(0, 0, target.width, target.height);
    }

    void destroyTargets() {
        if (!gl_) return;
        for (Target* target : {&scene_, &aoA_, &aoB_, &bloomHalfA_, &bloomHalfB_, &bloomQuarterA_, &bloomQuarterB_}) {
            if (target->tex) glDeleteTextures(1, &target->tex);
            if (target->depth) glDeleteTextures(1, &target->depth);
            if (target->fbo) gl_->DeleteFramebuffers(1, &target->fbo);
            *target = Target{};
        }
        sceneW_ = sceneH_ = halfW_ = halfH_ = quarterW_ = quarterH_ = 0;
        cachedW_ = cachedH_ = 0;
    }

    GL3* gl_{};
    GraphicsQualitySettings settings_{};
    bool ok_{};
    std::string error_;
    GLuint vao_{};
    GLuint composite_{}, ssao_{}, ssaoBlur_{}, bloomBright_{}, bloomDownsample_{}, bloomBlur_{};
    Target scene_, aoA_, aoB_, bloomHalfA_, bloomHalfB_, bloomQuarterA_, bloomQuarterB_;
    int width_{1}, height_{32}, cachedW_{}, cachedH_{};
    int sceneW_{}, sceneH_{}, halfW_{}, halfH_{}, quarterW_{}, quarterH_{};
    GLint uCompScene_{}, uCompAo_{}, uCompBloomHalf_{}, uCompBloomQuarter_{}, uCompTexel_{};
    GLint uCompExposure_{}, uCompVignette_{}, uCompSharpen_{}, uCompSaturation_{}, uCompBloomStrength_{};
    GLint uCompAoStrength_{}, uCompUseAo_{}, uCompUseBloom_{}, uCompUseSharpen_{};
    GLint uSsaoDepth_{}, uSsaoProjection_{}, uSsaoInvProjection_{}, uSsaoRadius_{}, uSsaoBias_{}, uSsaoSamples_{};
    GLint uBlurAo_{}, uBlurDepth_{}, uBlurTexel_{}, uBlurNear_{}, uBlurFar_{};
    GLint uBrightInput_{}, uBrightTexel_{}, uBrightThreshold_{}, uBrightKnee_{};
    GLint uDownInput_{}, uDownTexel_{};
    GLint uBloomBlurInput_{}, uBloomBlurTexel_{}, uBloomBlurDirection_{};
};
