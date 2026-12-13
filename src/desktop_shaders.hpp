#pragma once

namespace kinetra::desktop {

inline constexpr char vertexShader[] = R"GLSL(#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in float axial;
uniform mat4 uModel, uViewProjection, uLightMatrix;
out vec3 world, nrm;
out vec4 lightClip;
out float s;
void main() {
    vec4 p = uModel * vec4(position, 1);
    world = p.xyz;
    nrm = normalize(transpose(inverse(mat3(uModel))) * normal);
    lightClip = uLightMatrix * p;
    s = axial;
    gl_Position = uViewProjection * p;
}
)GLSL";

inline constexpr char depthShader[] = R"GLSL(#version 330 core
void main() {}
)GLSL";

inline constexpr char fragmentShader[] = R"GLSL(#version 330 core
in vec3 world, nrm;
in vec4 lightClip;
in float s;
out vec4 color;
uniform vec3 uEye, uBase;
uniform float uMetal, uRough, uAlpha;
uniform int uMode;
uniform sampler2DShadow uShadow;
uniform sampler1D uField;
const float PI = 3.14159265359;
const vec3 lightDir = normalize(vec3(0.52,0.84,0.45));

float visibility(vec3 n) {
    vec3 p = lightClip.xyz / lightClip.w * 0.5 + 0.5;
    if (p.z > 1 || any(lessThan(p.xy,vec2(0))) || any(greaterThan(p.xy,vec2(1)))) return 1;
    float bias = max(0.00029, 0.00115 * (1 - dot(n,lightDir)));
    vec2 stepSize = 1.0 / vec2(textureSize(uShadow,0));
    float sum = 0;
    for (int x=-1; x<=1; ++x)
        for (int y=-1; y<=1; ++y)
            sum += texture(uShadow, vec3(p.xy+vec2(x,y)*stepSize,p.z-bias));
    return sum / 9;
}
vec3 fresnel(float c, vec3 f) { return f + (1-f) * pow(1-c,5); }
vec3 directLight(vec3 n, vec3 v, vec3 l, vec3 diffuse, vec3 f0, vec3 radiance) {
    vec3 h = normalize(v+l);
    float nv = max(dot(n,v),0.002), nl = max(dot(n,l),0.0);
    float nh = max(dot(n,h),0.0), hv = max(dot(h,v),0.0);
    float a = uRough*uRough, a2 = a*a;
    float d = a2 / (PI * pow(nh*nh*(a2-1)+1,2));
    float k = pow(uRough+1,2)/8;
    float gn = nv / (nv*(1-k)+k), gl = nl / (nl*(1-k)+k);
    vec3 f = fresnel(hv,f0);
    return ((1-f)*diffuse/PI + d*gn*gl*f/max(4*nv*nl,0.002)) * radiance * nl;
}
vec3 environment(vec3 r) {
    vec3 result = mix(vec3(0.035,0.046,0.060),vec3(0.37,0.43,0.58),smoothstep(-0.15,0.87,r.y));
    result += vec3(3.2,2.9,2.45) * pow(max(dot(r,lightDir),0),8);
    result += vec3(0.16,1.35,2.1) * pow(max(dot(r,normalize(vec3(-0.67,0.42,-0.5))),0),11);
    result += vec3(1.7,1.35,0.98) * pow(max(dot(r,normalize(vec3(0.2,0.52,-0.82))),0),26);
    return result;
}
vec3 film(vec3 x) {
    return clamp((x*(2.51*x+0.03))/(x*(2.43*x+0.59)+0.14),0,1);
}
vec3 srgb(vec3 x) { return mix(12.92*x, 1.055*pow(x,vec3(1.0/2.4))-0.055,step(vec3(0.0031308),x)); }
vec3 palette(float value) {
    vec3 dark = vec3(0.026,0.062,0.38), cold = vec3(0.02,0.67,0.83), mid = vec3(0.18,0.81,0.43);
    vec3 warm = vec3(0.98,0.57,0.05), hot = vec3(0.99,0.10,0.045);
    float t = clamp(value,0,1)*4;
    if(t<1) return mix(dark,cold,t);
    if(t<2) return mix(cold,mid,t-1);
    if(t<3) return mix(mid,warm,t-2);
    return mix(warm,hot,t-3);
}
void main() {
    vec3 n = normalize(gl_FrontFacing ? nrm : -nrm), v = normalize(uEye-world);
    vec3 base = uBase;
    if (uMode == 2) {
        vec2 g = abs(fract(world.xz*10-0.5)-0.5) / max(fwidth(world.xz*10),vec2(0.001));
        float grid = (1-min(min(g.x,g.y),1))*0.54*exp(-dot(world.xz,world.xz)*1.3);
        float aperture = exp(-dot(world.xz,world.xz)*3);
        base = mix(vec3(0.005,0.009,0.014),vec3(0.019,0.033,0.049),aperture)+vec3(0.016,0.032,0.039)*grid;
    }
    if (uMode == 1) base = palette(texture(uField,s).r);
    float nv = max(dot(n,v),0.0);
    vec3 f0 = mix(vec3(0.04),base,uMetal);
    vec3 diff = base*(1-uMetal);
    vec3 ref = reflect(-v,n);
    vec3 illuminated = diff*(0.14+environment(n)*0.20);
    illuminated += mix(environment(ref), environment(n), uRough*uRough) * fresnel(nv,f0) * (1-0.55*uRough);
    illuminated += directLight(n,v,lightDir,diff,f0,vec3(6.6,6.1,5.4))*visibility(n);
    vec3 local = vec3(-0.78,0.62,-0.68)-world;
    illuminated += directLight(n,v,normalize(local),diff,f0,vec3(0.45,2.8,4.0))/(0.28+dot(local,local));
    if (uMode == 1) illuminated += base*0.23;
    float atmosphere = exp(-max(0,length(uEye-world)-0.75)*(uMode==2?0.8:0.19));
    vec3 linear = mix(vec3(0.010,0.015,0.023),illuminated*0.87,atmosphere);
    color = vec4(srgb(film(linear)), uAlpha);
}
)GLSL";

} // namespace kinetra::desktop
