// Shaders GLSL embebidos en el ejecutable (no hay archivos sueltos que perder).
#pragma once

// ---------------------------------------------------------------------------
// Compute shader: un hilo por píxel traza el rayo y acumula el resultado.
// ---------------------------------------------------------------------------
static const char* kRayTraceCS = R"GLSL(
#version 430
layout(local_size_x = 8, local_size_y = 8) in;
layout(rgba32f, binding = 0) uniform image2D uAccum;

struct Obj  { vec4 posType; vec4 sizeMat; vec4 colorRough; vec4 r0; vec4 r1; vec4 r2; };
struct Node { vec4 bmin; vec4 bmax; };  // bmin.w = hijo izq./primer objeto, bmax.w = cantidad (bits de int)
layout(std430, binding = 1) readonly buffer ObjBuf  { Obj objs[]; };
layout(std430, binding = 2) readonly buffer NodeBuf { Node nodes[]; };

uniform vec3  uCamPos, uCamRight, uCamUp, uCamFwd;
uniform float uTanHalfFov, uAspect;
uniform int   uFrame, uNumNodes, uMaxBounces;
uniform vec3  uSunDir;

const float INF = 1e30;
const float EPS = 1e-3;
const vec3  SUN_COLOR = vec3(1.0, 0.94, 0.85) * 2.6;

// --------------------------- números aleatorios ---------------------------
uint pcg(inout uint s) {
    s = s * 747796405u + 2891336453u;
    uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return (w >> 22u) ^ w;
}
float rnd(inout uint s) { return float(pcg(s)) * (1.0 / 4294967296.0); }
vec3 randomInSphere(inout uint s) {
    float z = rnd(s) * 2.0 - 1.0;
    float a = rnd(s) * 6.2831853;
    float r = sqrt(max(0.0, 1.0 - z * z));
    return vec3(r * cos(a), r * sin(a), z) * pow(rnd(s), 0.3333);
}

// ------------------------------ intersecciones ----------------------------
struct Hit { float t; vec3 n; int obj; };   // obj: -1 suelo, -2 nada

bool hitSphere(vec3 ro, vec3 rd, vec3 c, float r, float tmax, out float t, out vec3 n) {
    vec3 oc = ro - c;
    float b = dot(oc, rd);
    float h = b * b - (dot(oc, oc) - r * r);
    if (h < 0.0) return false;
    h = sqrt(h);
    t = -b - h;
    if (t < EPS) t = -b + h;          // estamos dentro (vidrio)
    if (t < EPS || t >= tmax) return false;
    n = (ro + rd * t - c) / r;
    return true;
}

bool hitBox(vec3 ro, vec3 rd, Obj o, float tmax, out float t, out vec3 n) {
    mat3 Rt = mat3(o.r0.xyz, o.r1.xyz, o.r2.xyz);   // = R transpuesta (mundo -> local)
    vec3 lro = Rt * (ro - o.posType.xyz);
    vec3 lrd = Rt * rd;
    lrd = mix(lrd, vec3(1e-7), lessThan(abs(lrd), vec3(1e-7)));
    vec3 m = 1.0 / lrd;
    vec3 k = abs(m) * o.sizeMat.xyz;
    vec3 t1 = -m * lro - k;
    vec3 t2 = -m * lro + k;
    float tN = max(max(t1.x, t1.y), t1.z);
    float tF = min(min(t2.x, t2.y), t2.z);
    if (tN > tF || tF < EPS) return false;
    vec3 ln;
    if (tN > EPS) { t = tN; ln = -sign(lrd) * step(t1.yzx, t1.xyz) * step(t1.zxy, t1.xyz); }
    else          { t = tF; ln =  sign(lrd) * step(t2.xyz, t2.yzx) * step(t2.xyz, t2.zxy); }
    if (t >= tmax) return false;
    n = transpose(Rt) * ln;
    return true;
}

bool hitObject(vec3 ro, vec3 rd, int i, float tmax, out float t, out vec3 n) {
    Obj o = objs[i];
    if (o.posType.w < 0.5) return hitSphere(ro, rd, o.posType.xyz, o.sizeMat.x, tmax, t, n);
    return hitBox(ro, rd, o, tmax, t, n);
}

float hitAabb(vec3 bmin, vec3 bmax, vec3 ro, vec3 inv, float tmax) {
    vec3 t1 = (bmin - ro) * inv, t2 = (bmax - ro) * inv;
    vec3 lo = min(t1, t2), hi = max(t1, t2);
    float tn = max(max(lo.x, lo.y), lo.z);
    float tf = min(min(hi.x, hi.y), hi.z);
    return (tf >= max(tn, 0.0) && tn < tmax) ? tn : INF;
}

// Recorre la BVH buscando el impacto más cercano.
void traceScene(vec3 ro, vec3 rd, inout Hit h) {
    if (uNumNodes == 0) return;
    vec3 inv = 1.0 / mix(rd, vec3(1e-7), lessThan(abs(rd), vec3(1e-7)));
    int stack[32];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        Node nd = nodes[stack[--sp]];
        if (hitAabb(nd.bmin.xyz, nd.bmax.xyz, ro, inv, h.t) >= INF) continue;
        int lf = floatBitsToInt(nd.bmin.w);
        int cnt = floatBitsToInt(nd.bmax.w);
        if (cnt > 0) {
            for (int i = lf; i < lf + cnt; ++i) {
                float t; vec3 n;
                if (hitObject(ro, rd, i, h.t, t, n)) { h.t = t; h.n = n; h.obj = i; }
            }
        } else if (sp < 30) {
            float ta = hitAabb(nodes[lf].bmin.xyz, nodes[lf].bmax.xyz, ro, inv, h.t);
            float tb = hitAabb(nodes[lf + 1].bmin.xyz, nodes[lf + 1].bmax.xyz, ro, inv, h.t);
            // Apilar primero el lejano para visitar antes el cercano
            if (ta <= tb) { if (tb < INF) stack[sp++] = lf + 1; if (ta < INF) stack[sp++] = lf; }
            else          { if (ta < INF) stack[sp++] = lf;     if (tb < INF) stack[sp++] = lf + 1; }
        }
    }
}

// Visibilidad hacia el sol (1 = iluminado, 0 = sombra). El vidrio deja pasar algo de luz.
float sunVisibility(vec3 ro, vec3 rd) {
    if (uNumNodes == 0) return 1.0;
    vec3 inv = 1.0 / mix(rd, vec3(1e-7), lessThan(abs(rd), vec3(1e-7)));
    float vis = 1.0;
    int stack[32];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        Node nd = nodes[stack[--sp]];
        if (hitAabb(nd.bmin.xyz, nd.bmax.xyz, ro, inv, INF) >= INF) continue;
        int lf = floatBitsToInt(nd.bmin.w);
        int cnt = floatBitsToInt(nd.bmax.w);
        if (cnt > 0) {
            for (int i = lf; i < lf + cnt; ++i) {
                float t; vec3 n;
                if (hitObject(ro, rd, i, INF, t, n)) {
                    if ((int(objs[i].sizeMat.w + 0.5) & 7) == 2) vis *= 0.6;
                    else return 0.0;
                }
            }
        } else if (sp < 30) {
            stack[sp++] = lf;
            stack[sp++] = lf + 1;
        }
    }
    return vis;
}

// ------------------------------- materiales -------------------------------
vec3 sky(vec3 rd) {
    vec3 horizon = vec3(0.62, 0.70, 0.82);
    vec3 zenith  = vec3(0.16, 0.33, 0.70);
    vec3 col = rd.y > 0.0 ? mix(horizon, zenith, pow(rd.y, 0.6)) : mix(horizon, vec3(0.32, 0.30, 0.28), min(1.0, -rd.y * 4.0));
    float s = max(dot(rd, uSunDir), 0.0);
    col += SUN_COLOR * (pow(s, 2000.0) * 40.0 + pow(s, 16.0) * 0.12);
    return col;
}

vec3 groundAlbedo(vec3 p, float dist) {
    vec2 g = p.xz;
    float checker = mod(floor(g.x) + floor(g.y), 2.0);
    vec3 a = mix(vec3(0.20, 0.21, 0.23), vec3(0.45, 0.46, 0.48), checker);
    vec2 f = abs(fract(g) - 0.5);
    float line = smoothstep(0.485, 0.5, max(f.x, f.y));
    a = mix(a, vec3(0.25), line * 0.6);
    return mix(a, vec3(0.32, 0.33, 0.35), smoothstep(20.0, 70.0, dist));  // evita aliasing lejano
}

vec3 shadeDiffuse(vec3 p, vec3 n, vec3 albedo, inout uint seed) {
    vec3 L = uSunDir;
    if (uFrame > 0) L = normalize(L + randomInSphere(seed) * 0.035);   // sombras suaves al refinar
    float ndl = max(dot(n, L), 0.0);
    float vis = ndl > 0.0 ? sunVisibility(p, L) : 0.0;
    vec3 ambient = mix(vec3(0.30, 0.27, 0.24), vec3(0.45, 0.55, 0.75), 0.5 + 0.5 * n.y) * 0.45;
    return albedo * (SUN_COLOR * ndl * vis + ambient);
}

vec3 trace(vec3 ro, vec3 rd, inout uint seed) {
    vec3 col = vec3(0.0);
    vec3 thr = vec3(1.0);   // "cuánta luz" sigue llegando por este camino
    float travelled = 0.0;
    bool stochastic = uFrame > 0;
    for (int bounce = 0; bounce <= uMaxBounces; ++bounce) {
        Hit h;
        h.t = INF; h.obj = -2; h.n = vec3(0.0, 1.0, 0.0);
        if (rd.y < -1e-6) {
            float t = -ro.y / rd.y;
            if (t > EPS) { h.t = t; h.obj = -1; }
        }
        traceScene(ro, rd, h);
        if (h.obj == -2) { col += thr * sky(rd); return col; }

        travelled += h.t;
        vec3 p = ro + rd * h.t;
        bool front = dot(rd, h.n) < 0.0;
        vec3 n = front ? h.n : -h.n;
        int mat = 0;
        vec3 albedo;
        float rough = 0.0;
        if (h.obj == -1) {
            albedo = groundAlbedo(p, travelled);
        } else {
            Obj o = objs[h.obj];
            int m = int(o.sizeMat.w + 0.5);
            mat = m & 7;
            albedo = o.colorRough.rgb;
            rough = o.colorRough.w;
            if (m >= 8) col += thr * vec3(0.30, 0.22, 0.04);   // objeto resaltado (bajo la mira)
        }
        float cosi = clamp(dot(-rd, n), 0.0, 1.0);
        float fres = pow(1.0 - cosi, 5.0);

        if (mat == 0) {
            // Difuso con una capa de barniz (reflejo de Fresnel)
            float F = 0.04 + 0.96 * fres;
            col += thr * (1.0 - F) * shadeDiffuse(p + n * EPS, n, albedo, seed);
            thr *= F;
            rd = reflect(rd, n);
            ro = p + n * EPS;
        } else if (mat == 1) {
            // Metal: refleja tintado con su color
            thr *= albedo + (1.0 - albedo) * fres;
            vec3 r = reflect(rd, n);
            if (rough > 0.0) {
                r = normalize(r + rough * randomInSphere(seed));
                if (dot(r, n) < 0.0) r = reflect(r, n);
            }
            rd = r;
            ro = p + n * EPS;
        } else {
            // Vidrio: refracción (ley de Snell) + reflexión de Fresnel
            float eta = front ? (1.0 / 1.5) : 1.5;
            vec3 refr = refract(rd, n, eta);
            float F = 0.04 + 0.96 * fres;
            bool tir = dot(refr, refr) < 1e-6;   // reflexión interna total
            if (front) thr *= mix(vec3(1.0), albedo, 0.6);
            if (tir) {
                rd = reflect(rd, n);
                ro = p + n * EPS;
            } else if (stochastic) {
                if (rnd(seed) < F) { rd = reflect(rd, n); ro = p + n * EPS; }
                else               { rd = refr;          ro = p - n * EPS; }
            } else {
                col += thr * F * sky(reflect(rd, n));
                thr *= 1.0 - F;
                rd = refr;
                ro = p - n * EPS;
            }
        }
        if (max(thr.x, max(thr.y, thr.z)) < 0.03) return col;
    }
    return col + thr * sky(rd) * 0.5;
}

void main() {
    ivec2 pix = ivec2(gl_GlobalInvocationID.xy);
    ivec2 size = imageSize(uAccum);
    if (pix.x >= size.x || pix.y >= size.y) return;

    uint seed = uint(pix.x) * 1973u + uint(pix.y) * 9277u + uint(uFrame) * 26699u;
    pcg(seed);
    vec2 jitter = uFrame > 0 ? vec2(rnd(seed), rnd(seed)) : vec2(0.5);   // antialiasing al refinar
    vec2 uv = (vec2(pix) + jitter) / vec2(size) * 2.0 - 1.0;
    vec3 rd = normalize(uCamFwd + uv.x * uTanHalfFov * uAspect * uCamRight + uv.y * uTanHalfFov * uCamUp);

    vec3 c = min(trace(uCamPos, rd, seed), vec3(30.0));
    if (uFrame > 0) {
        vec3 prev = imageLoad(uAccum, pix).rgb;
        c = mix(prev, c, 1.0 / float(uFrame + 1));
    }
    imageStore(uAccum, pix, vec4(c, 1.0));
}
)GLSL";

// ---------------------------------------------------------------------------
// Pasada final: muestra la imagen con tonemapping, gamma y la mira.
// ---------------------------------------------------------------------------
static const char* kDisplayVS = R"GLSL(
#version 430
out vec2 vUv;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);   // triángulo que cubre la pantalla
    vUv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)GLSL";

static const char* kDisplayFS = R"GLSL(
#version 430
in vec2 vUv;
out vec4 fragColor;
uniform sampler2D uTex;
uniform vec2 uScreen;
uniform int uCrosshair;
uniform int uGrabbing;

vec3 aces(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec3 c = texture(uTex, vUv).rgb;
    c = aces(c * 0.7);
    c = pow(c, vec3(1.0 / 2.2));
    vec2 q = vUv - 0.5;
    c *= 1.0 - dot(q, q) * 0.35;   // viñeta suave
    if (uCrosshair == 1) {
        vec2 d = abs(gl_FragCoord.xy - floor(uScreen * 0.5) - 0.5);
        bool cross = (d.x < 1.0 && d.y > 3.0 && d.y < 10.0) || (d.y < 1.0 && d.x > 3.0 && d.x < 10.0);
        if (cross) c = uGrabbing == 1 ? vec3(1.0, 0.75, 0.2) : vec3(1.0);
    }
    fragColor = vec4(c, 1.0);
}
)GLSL";
