#pragma once
namespace scany {
static const char* kMeshVs = R"(#version 300 es
layout(location=0) in vec3 aP; layout(location=1) in vec3 aN; layout(location=2) in vec4 aC;
layout(location=3) in uvec4 aA; layout(location=4) in float aD; layout(location=5) in vec2 aU;
uniform mat4 uM, uV, uPr;
out vec3 vE, vN, vW; out vec4 vC; flat out uvec4 vA; out float vD; out vec2 vU;
void main() { vec4 w = uM * vec4(aP, 1.0); vW = w.xyz; vec4 e = uV * w; vE = e.xyz; vN = mat3(uV) * mat3(uM) * aN; vC = aC; vA = aA; vD = aD; vU = aU; gl_Position = uPr * e; }
)";
static const char* kMeshFs = R"(#version 300 es
precision highp float; precision highp int;
in vec3 vE, vN, vW; in vec4 vC; flat in uvec4 vA; in float vD; in vec2 vU;
uniform int uMode; uniform vec3 uBase; uniform float uAlpha, uHeat; uniform bool uTex, uOrtho, uHasC, uClip; uniform vec4 uPlane;
uniform sampler2D uT; uniform highp sampler2D uFeat;
out vec4 o;
vec3 heat(float d) {
  float t = clamp(d / uHeat, -1.0, 1.0) * 2.0;
  vec3 a = vec3(0.169,0.294,0.847), b = vec3(0.133,0.722,0.902), c = vec3(0.835,0.859,0.882), e = vec3(0.949,0.769,0.220), f = vec3(0.886,0.255,0.180);
  return t < -1.0 ? mix(a, b, t + 2.0) : t < 0.0 ? mix(b, c, t + 1.0) : t < 1.0 ? mix(c, e, t) : mix(e, f, t - 1.0);
}
void main() {
  if (uClip && dot(uPlane.xyz, vW) + uPlane.w < 0.0) discard;
  vec3 view = uOrtho ? vec3(0.0, 0.0, 1.0) : normalize(-vE);
  vec3 F = cross(dFdx(vE), dFdy(vE)); float fl = length(F); F = fl > 0.0 ? F / fl : view; if (dot(F, view) < 0.0) F = -F;
  vec3 N = normalize(vN + 1e-9); bool back = !gl_FrontFacing; if (back) N = -N;
  N = normalize(mix(F, N, smoothstep(0.80, 0.94, dot(N, F))));
  vec3 b = uBase; float lit = 1.0;
  vec4 ft = texelFetch(uFeat, ivec2(int(vA.x), int(vA.y)), 0);
  if (uMode == 1) { if (uTex) { b = texture(uT, vU).rgb; lit = 0.45; } else if (uHasC) { b = vC.a > 0.5 ? vC.rgb : vec3(0.62); lit = 0.5; } }
  else if (uMode == 2) b = ft.rgb;
  else if (uMode == 3) { b = (vD == vD && abs(vD) < 1e8) ? heat(vD) : vec3(0.349,0.388,0.435); lit = 0.6; }
  bool hl = ft.a > 0.9 && (vA.x + vA.y) > 0u;
  if (hl) b = mix(b, vec3(0.20, 0.86, 1.0), 0.65);
  if (vA.z > 0u) b = mix(b, vec3(1.0, 0.48, 0.13), 0.7);
  if (back) b = mix(b * 0.45, vec3(0.42, 0.30, 0.26), 0.55);
  vec3 L1 = normalize(vec3(0.38, 0.62, 0.72)), L2 = normalize(vec3(-0.75, 0.05, 0.55)), L3 = normalize(vec3(0.1, -0.8, 0.3));
  float d1 = max(dot(N, L1), 0.0), d2 = max(dot(N, L2), 0.0), d3 = max(dot(N, L3), 0.0), nv = max(dot(N, view), 0.0);
  float dif = 0.30 + 0.58 * d1 + 0.32 * d2 + 0.14 * d3;
  vec3 c = b * mix(1.0, dif * 1.05, lit);
  float sp = pow(max(dot(N, normalize(L1 + view)), 0.0), 42.0) * 0.22 * lit;
  float rim = pow(1.0 - nv, 3.0) * 0.16 * lit;
  c += vec3(sp) + vec3(0.55, 0.72, 1.0) * rim;
  if (hl) c += vec3(0.03, 0.10, 0.12);
  float al = uAlpha;
  if (uMode == 4) { float r = pow(1.0 - nv, 1.6); c = mix(vec3(0.22, 0.42, 0.58), vec3(0.72, 0.92, 1.0), r); if (vA.z > 0u) c = vec3(1.0, 0.5, 0.15); al = 0.07 + 0.55 * r; }
  o = vec4(c, al);
}
)";
static const char* kPointVs = R"(#version 300 es
layout(location=0) in vec3 aP; layout(location=1) in vec3 aN; layout(location=2) in vec4 aC; layout(location=3) in uvec4 aA;
uniform mat4 uM, uV, uPr; uniform float uSize, uWorld, uH;
out vec3 vN, vW; out vec4 vC; flat out uint vS;
void main() { vec4 w = uM * vec4(aP, 1.0); vW = w.xyz; vec4 e = uV * w; gl_Position = uPr * e; vN = mat3(uV) * mat3(uM) * aN; vC = aC; vS = aA.z;
  float s = uWorld * uPr[1][1] * uH * 0.5 / max(gl_Position.w, 1e-3); gl_PointSize = clamp(max(s, uSize), 1.0, 40.0); }
)";
static const char* kPointFs = R"(#version 300 es
precision highp float;
in vec3 vN, vW; in vec4 vC; flat in uint vS; uniform int uMode; uniform vec3 uBase; uniform bool uHasC, uClip; uniform vec4 uPlane; uniform float uAlpha;
out vec4 o;
void main() {
  if (uClip && dot(uPlane.xyz, vW) + uPlane.w < 0.0) discard;
  vec2 q = gl_PointCoord * 2.0 - 1.0; if (dot(q, q) > 1.0) discard;
  vec3 b = (uMode == 1 && uHasC) ? (vC.a > 0.5 ? vC.rgb : vec3(0.62)) : uMode == 5 ? vC.rgb : uBase;
  float l = length(vN), k = 1.0;
  if (l > 0.3 && uMode != 5) { vec3 N = vN / l; if (N.z < 0.0) N = -N; float d = 0.30 + 0.62 * max(dot(N, normalize(vec3(0.38, 0.62, 0.72))), 0.0) + 0.22 * max(dot(N, normalize(vec3(-0.75, 0.05, 0.55))), 0.0); k = mix(1.0, d, (uMode == 1 && uHasC) ? 0.45 : 1.0); }
  if (vS > 0u) b = mix(b, vec3(1.0, 0.48, 0.13), 0.8);
  o = vec4(b * k, uAlpha);
}
)";
static const char* kLineVs = R"(#version 300 es
layout(location=0) in vec3 aA; layout(location=1) in vec3 aB; layout(location=2) in vec4 aC; layout(location=3) in vec3 aK;
uniform mat4 uVP; uniform vec2 uS; out vec4 vC; out float vT;
void main() {
  vec4 a = uVP * vec4(aA, 1.0), b = uVP * vec4(aB, 1.0); const float n = 1e-3;
  if (a.w < n && b.w < n) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); vC = aC; vT = 0.0; return; }
  if (a.w < n) a = mix(a, b, (n - a.w) / (b.w - a.w)); else if (b.w < n) b = mix(b, a, (n - b.w) / (a.w - b.w));
  vec2 pa = a.xy / a.w * uS, pb = b.xy / b.w * uS, d = pb - pa; float l = length(d); d = l > 1e-4 ? d / l : vec2(1.0, 0.0);
  vec4 p = aK.x < 0.5 ? a : b; vec2 off = (vec2(-d.y, d.x) * aK.y + d * (aK.x * 2.0 - 1.0) * 0.5) * (aK.z + 1.0) / uS;
  gl_Position = p; gl_Position.xy += off * p.w; gl_Position.z -= 0.0008 * p.w; vC = aC; vT = aK.y * (aK.z + 1.0) / aK.z;
}
)";
static const char* kLineFs = R"(#version 300 es
precision highp float; in vec4 vC; in float vT; uniform float uAlpha; out vec4 o;
void main() { float a = 1.0 - smoothstep(0.8, 1.25, abs(vT)); o = vec4(vC.rgb, vC.a * uAlpha * a); if (o.a < 0.004) discard; }
)";
static const char* kDotVs = R"(#version 300 es
layout(location=0) in vec3 aP; layout(location=1) in vec4 aC; layout(location=2) in float aS; uniform mat4 uVP; out vec4 vC;
void main() { gl_Position = uVP * vec4(aP, 1.0); gl_Position.z -= 0.0012 * gl_Position.w; gl_PointSize = aS; vC = aC; }
)";
static const char* kDotFs = R"(#version 300 es
precision highp float; in vec4 vC; uniform float uAlpha; out vec4 o;
void main() { float r = length(gl_PointCoord * 2.0 - 1.0); if (r > 1.0) discard; vec3 c = r > 0.62 ? vec3(1.0) : vC.rgb; o = vec4(c, vC.a * uAlpha * (1.0 - smoothstep(0.88, 1.0, r))); }
)";
static const char* kBgVs = R"(#version 300 es
out vec2 v; void main() { vec2 p = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0); v = p; gl_Position = vec4(p, 0.9999, 1.0); }
)";
static const char* kBgFs = R"(#version 300 es
precision highp float; in vec2 v; uniform vec3 uBg; out vec4 o;
void main() { float t = 0.5 + 0.5 * v.y; float r = length(v * vec2(0.8, 0.9) - vec2(0.0, 0.15)); vec3 c = uBg * mix(0.75, 1.35, t) + vec3(0.035, 0.05, 0.075) * exp(-r * r * 1.4);
  float n = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453); o = vec4(c + (n - 0.5) / 255.0, 1.0); }
)";
}  // namespace scany
