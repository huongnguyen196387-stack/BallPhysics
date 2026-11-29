// Bóng vật lý cho Android - NativeActivity + OpenGL ES 2.0 (không cần thư viện ngoài)
//
// Cách chơi:
//   - Chạm vào bóng: nắm bóng, kéo rồi thả tay để ném
//   - Chạm vào chỗ trống: tạo bóng mới và nắm luôn
//   - Nghiêng điện thoại: trọng lực đổi hướng (cảm biến gia tốc)
//   - Phím tăng âm lượng: hất tất cả bóng lên
//   - Phím giảm âm lượng: đặt lại

#include <android/log.h>
#include <android/sensor.h>
#include <android_native_app_glue.h>
#include <EGL/egl.h>
#include <GLES2/gl2.h>
#include <time.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#define LOG_TAG "BallPhysics"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

// ---------- Vector 2D ----------
struct Vec2 { float x = 0, y = 0; };
static inline Vec2  operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
static inline Vec2  operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
static inline Vec2  operator*(Vec2 a, float s) { return {a.x * s, a.y * s}; }
static inline float Dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
static inline float Len(Vec2 a) { return std::sqrt(Dot(a, a)); }

// ---------- Hằng số vật lý ----------
constexpr float RESTITUTION = 0.75f;   // độ nảy
constexpr float AIR_DRAG    = 0.15f;   // lực cản không khí
constexpr float FRICTION    = 1.5f;    // ma sát khi lăn sát tường/sàn
constexpr float HAND_K      = 700.0f;  // độ cứng "lò xo" của ngón tay
constexpr float HAND_C      = 38.0f;   // giảm chấn của ngón tay
constexpr int   SUBSTEPS    = 4;
constexpr int   MAX_BALLS   = 60;
constexpr float G_SCREENS   = 2.2f;    // trọng lực = 2.2 chiều cao màn hình / s^2

struct Ball {
    Vec2  pos, vel;
    float r = 0, mass = 1;
    float cr = 1, cg = 1, cb = 1;
    bool  held = false;
    Vec2  grab;  // vị trí nắm so với tâm bóng
};

struct AppState {
    android_app* app = nullptr;

    EGLDisplay dpy  = EGL_NO_DISPLAY;
    EGLSurface surf = EGL_NO_SURFACE;
    EGLContext ctx  = EGL_NO_CONTEXT;
    int w = 0, h = 0;
    bool focused = false;

    GLuint prog = 0;
    GLint  uRes = -1;

    std::vector<Ball>  balls;
    std::vector<float> verts;

    bool touching = false;
    Vec2 touch, prevTouch, handVel;

    Vec2 gTarget{0.0f, 1.0f}, gCur{0.0f, 1.0f};  // hướng trọng lực (1.0 = bình thường)

    ASensorManager*    sm    = nullptr;
    const ASensor*     accel = nullptr;
    ASensorEventQueue* queue = nullptr;

    double lastTime = 0;
    std::mt19937 rng{12345};
};
static AppState A;

static float Rnd(float lo, float hi) {
    return std::uniform_real_distribution<float>(lo, hi)(A.rng);
}

static double NowSec() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

// ---------- Thế giới vật lý ----------
static Ball MakeBall(Vec2 p) {
    Ball b;
    b.pos = p;
    b.r = A.w * Rnd(0.04f, 0.085f);
    b.mass = b.r * b.r;
    b.cr = Rnd(0.35f, 1.0f);
    b.cg = Rnd(0.35f, 1.0f);
    b.cb = Rnd(0.35f, 1.0f);
    return b;
}

static void ResetWorld() {
    A.balls.clear();
    for (int i = 0; i < 6; i++)
        A.balls.push_back(MakeBall({A.w * (0.15f + 0.14f * i), A.h * (0.15f + 0.05f * (i % 2))}));
}

static void AddBall(Vec2 p, bool hold) {
    if ((int)A.balls.size() >= MAX_BALLS) A.balls.erase(A.balls.begin());
    Ball b = MakeBall(p);
    b.held = hold;
    A.balls.push_back(b);
}

static bool CollideWalls(Ball& b) {
    const float W = (float)A.w, H = (float)A.h;
    const float rest = 0.03f * H;  // dưới ngưỡng này coi như nằm yên
    bool contact = false;

    if (b.pos.x - b.r < 0) {
        b.pos.x = b.r; contact = true;
        b.vel.x = (std::fabs(b.vel.x) < rest) ? 0 : -b.vel.x * RESTITUTION;
    }
    if (b.pos.x + b.r > W) {
        b.pos.x = W - b.r; contact = true;
        b.vel.x = (std::fabs(b.vel.x) < rest) ? 0 : -b.vel.x * RESTITUTION;
    }
    if (b.pos.y - b.r < 0) {
        b.pos.y = b.r; contact = true;
        b.vel.y = (std::fabs(b.vel.y) < rest) ? 0 : -b.vel.y * RESTITUTION;
    }
    if (b.pos.y + b.r > H) {
        b.pos.y = H - b.r; contact = true;
        b.vel.y = (std::fabs(b.vel.y) < rest) ? 0 : -b.vel.y * RESTITUTION;
    }
    return contact;
}

static void CollideBalls(Ball& a, Ball& b) {
    Vec2 d = b.pos - a.pos;
    float dist = Len(d);
    float minDist = a.r + b.r;
    if (dist >= minDist || dist < 1e-4f) return;

    Vec2 n = d * (1.0f / dist);
    float invA = a.held ? 0.0f : 1.0f / a.mass;
    float invB = b.held ? 0.0f : 1.0f / b.mass;
    float invSum = invA + invB;
    if (invSum == 0) return;

    float overlap = minDist - dist;
    a.pos = a.pos - n * (overlap * invA / invSum);
    b.pos = b.pos + n * (overlap * invB / invSum);

    float relVel = Dot(b.vel - a.vel, n);
    if (relVel > 0) return;
    float j = -(1.0f + RESTITUTION) * relVel / invSum;
    a.vel = a.vel - n * (j * invA);
    b.vel = b.vel + n * (j * invB);
}

static void Step(float dt) {
    const float gAccel = G_SCREENS * A.h;
    const float maxSpeed = 6.0f * A.h;

    for (Ball& b : A.balls) {
        Vec2 acc = A.gCur * gAccel - b.vel * AIR_DRAG;

        if (b.held && A.touching) {
            Vec2 target = A.touch - b.grab;
            acc = acc + (target - b.pos) * HAND_K - b.vel * HAND_C;
        }

        b.vel = b.vel + acc * dt;
        float sp = Len(b.vel);
        if (sp > maxSpeed) b.vel = b.vel * (maxSpeed / sp);

        b.pos = b.pos + b.vel * dt;

        if (CollideWalls(b)) b.vel = b.vel * (1.0f - std::min(1.0f, FRICTION * dt));
    }

    for (size_t i = 0; i < A.balls.size(); i++)
        for (size_t j = i + 1; j < A.balls.size(); j++)
            CollideBalls(A.balls[i], A.balls[j]);

    for (Ball& b : A.balls) CollideWalls(b);
}

static void Update(float frameDt) {
    // làm mượt hướng trọng lực theo cảm biến
    float k = std::min(1.0f, 8.0f * frameDt);
    A.gCur = A.gCur + (A.gTarget - A.gCur) * k;

    // vận tốc của ngón tay (để ném)
    if (A.touching) {
        Vec2 raw = (A.touch - A.prevTouch) * (1.0f / std::max(frameDt, 1e-4f));
        A.handVel = A.handVel * 0.7f + raw * 0.3f;
        A.prevTouch = A.touch;
    }

    float dt = frameDt / SUBSTEPS;
    for (int i = 0; i < SUBSTEPS; i++) Step(dt);
}

// ---------- Cảm ứng ----------
static void TouchDown(Vec2 p) {
    A.touching = true;
    A.touch = A.prevTouch = p;
    A.handVel = {0, 0};

    for (int i = (int)A.balls.size() - 1; i >= 0; i--) {
        Ball& b = A.balls[i];
        if (Len(p - b.pos) <= b.r * 1.15f) {  // nới nhẹ vùng chạm cho dễ nắm
            b.held = true;
            b.grab = p - b.pos;
            return;
        }
    }
    AddBall(p, true);  // chạm chỗ trống: tạo bóng mới và nắm luôn
}

static void TouchUp() {
    for (Ball& b : A.balls) {
        if (b.held) {
            b.held = false;
            b.vel = b.vel * 0.5f + A.handVel * 0.5f;
        }
    }
    A.touching = false;
}

static void Kick() {
    for (Ball& b : A.balls) b.vel.y -= A.h * Rnd(1.0f, 2.0f);
}

static int32_t OnInput(android_app*, AInputEvent* ev) {
    int type = AInputEvent_getType(ev);

    if (type == AINPUT_EVENT_TYPE_MOTION) {
        int act = AMotionEvent_getAction(ev) & AMOTION_EVENT_ACTION_MASK;
        Vec2 p{AMotionEvent_getX(ev, 0), AMotionEvent_getY(ev, 0)};
        switch (act) {
            case AMOTION_EVENT_ACTION_DOWN:   TouchDown(p); break;
            case AMOTION_EVENT_ACTION_MOVE:   if (A.touching) A.touch = p; break;
            case AMOTION_EVENT_ACTION_UP:
            case AMOTION_EVENT_ACTION_CANCEL: TouchUp(); break;
            default: break;
        }
        return 1;
    }

    if (type == AINPUT_EVENT_TYPE_KEY && AKeyEvent_getAction(ev) == AKEY_EVENT_ACTION_DOWN) {
        int key = AKeyEvent_getKeyCode(ev);
        if (key == AKEYCODE_VOLUME_UP)   { Kick();       return 1; }
        if (key == AKEYCODE_VOLUME_DOWN) { ResetWorld(); return 1; }
    }
    return 0;
}

// ---------- OpenGL ES ----------
static const char* VS = R"(
attribute vec2 aPos;
attribute vec2 aUV;
attribute vec3 aCol;
uniform vec2 uRes;
varying vec2 vUV;
varying vec3 vCol;
void main() {
    vec2 ndc = vec2(aPos.x / uRes.x * 2.0 - 1.0, 1.0 - aPos.y / uRes.y * 2.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    vUV = aUV;
    vCol = aCol;
}
)";

static const char* FS = R"(
precision mediump float;
varying vec2 vUV;
varying vec3 vCol;
void main() {
    float d = length(vUV);
    float a = 1.0 - smoothstep(0.93, 1.0, d);
    float hl = smoothstep(0.55, 0.0, length(vUV - vec2(-0.35, -0.35)));
    float rim = smoothstep(0.75, 1.0, d);
    vec3 c = vCol * (1.0 - 0.35 * rim) + vec3(hl * 0.45);
    gl_FragColor = vec4(c * a, a);
}
)";

static GLuint Compile(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char buf[512];
        glGetShaderInfoLog(s, sizeof(buf), nullptr, buf);
        LOGE("Shader error: %s", buf);
    }
    return s;
}

static bool InitGL() {
    A.dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    eglInitialize(A.dpy, nullptr, nullptr);

    const EGLint cfgAttr[] = {
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
        EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
        EGL_NONE};
    EGLConfig cfg;
    EGLint n = 0;
    if (!eglChooseConfig(A.dpy, cfgAttr, &cfg, 1, &n) || n < 1) {
        LOGE("Khong tim duoc EGL config");
        return false;
    }

    EGLint fmt;
    eglGetConfigAttrib(A.dpy, cfg, EGL_NATIVE_VISUAL_ID, &fmt);
    ANativeWindow_setBuffersGeometry(A.app->window, 0, 0, fmt);

    A.surf = eglCreateWindowSurface(A.dpy, cfg, A.app->window, nullptr);
    const EGLint ctxAttr[] = {EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE};
    A.ctx = eglCreateContext(A.dpy, cfg, EGL_NO_CONTEXT, ctxAttr);
    if (eglMakeCurrent(A.dpy, A.surf, A.surf, A.ctx) == EGL_FALSE) {
        LOGE("eglMakeCurrent that bai");
        return false;
    }

    EGLint w, h;
    eglQuerySurface(A.dpy, A.surf, EGL_WIDTH, &w);
    eglQuerySurface(A.dpy, A.surf, EGL_HEIGHT, &h);
    A.w = w;
    A.h = h;

    GLuint vs = Compile(GL_VERTEX_SHADER, VS);
    GLuint fs = Compile(GL_FRAGMENT_SHADER, FS);
    A.prog = glCreateProgram();
    glAttachShader(A.prog, vs);
    glAttachShader(A.prog, fs);
    glBindAttribLocation(A.prog, 0, "aPos");
    glBindAttribLocation(A.prog, 1, "aUV");
    glBindAttribLocation(A.prog, 2, "aCol");
    glLinkProgram(A.prog);
    A.uRes = glGetUniformLocation(A.prog, "uRes");

    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);  // alpha đã nhân sẵn trong shader

    if (A.balls.empty()) {
        ResetWorld();
    } else {
        for (Ball& b : A.balls) {  // giữ bóng nằm trong màn hình nếu kích thước đổi
            b.pos.x = std::min(std::max(b.pos.x, b.r), A.w - b.r);
            b.pos.y = std::min(std::max(b.pos.y, b.r), A.h - b.r);
        }
    }
    LOGI("Khoi tao GL xong: %dx%d", A.w, A.h);
    return true;
}

static void TermGL() {
    if (A.dpy != EGL_NO_DISPLAY) {
        eglMakeCurrent(A.dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (A.ctx != EGL_NO_CONTEXT) eglDestroyContext(A.dpy, A.ctx);
        if (A.surf != EGL_NO_SURFACE) eglDestroySurface(A.dpy, A.surf);
        eglTerminate(A.dpy);
    }
    A.dpy = EGL_NO_DISPLAY;
    A.ctx = EGL_NO_CONTEXT;
    A.surf = EGL_NO_SURFACE;
    A.prog = 0;
}

static void PushQuad(Vec2 c, float r, float R, float G, float B) {
    const float x0 = c.x - r, x1 = c.x + r, y0 = c.y - r, y1 = c.y + r;
    const float q[6][4] = {
        {x0, y0, -1, -1}, {x1, y0, 1, -1}, {x0, y1, -1, 1},
        {x1, y0, 1, -1},  {x1, y1, 1, 1},  {x0, y1, -1, 1}};
    for (const auto& v : q) {
        const float a[7] = {v[0], v[1], v[2], v[3], R, G, B};
        A.verts.insert(A.verts.end(), a, a + 7);
    }
}

static void Draw() {
    glViewport(0, 0, A.w, A.h);
    glClearColor(0.09f, 0.10f, 0.13f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    A.verts.clear();
    for (const Ball& b : A.balls) PushQuad(b.pos, b.r, b.cr, b.cg, b.cb);
    if (A.touching) PushQuad(A.touch, A.w * 0.012f, 1.0f, 1.0f, 1.0f);

    glUseProgram(A.prog);
    glUniform2f(A.uRes, (float)A.w, (float)A.h);

    const GLsizei stride = 7 * sizeof(float);
    const float* base = A.verts.data();
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, base);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, base + 2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, base + 4);
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(A.verts.size() / 7));

    eglSwapBuffers(A.dpy, A.surf);
}

// ---------- Cảm biến gia tốc (nghiêng máy) ----------
static void SensorsOn() {
    if (A.accel && A.queue) {
        ASensorEventQueue_enableSensor(A.queue, A.accel);
        ASensorEventQueue_setEventRate(A.queue, A.accel, 16666);
    }
}

static void SensorsOff() {
    if (A.accel && A.queue) ASensorEventQueue_disableSensor(A.queue, A.accel);
}

static void DrainSensors() {
    ASensorEvent ev;
    while (ASensorEventQueue_getEvents(A.queue, &ev, 1) > 0) {
        if (ev.type == ASENSOR_TYPE_ACCELEROMETER) {
            // Máy dựng đứng: ay = +9.8 -> trọng lực hướng xuống màn hình (+y)
            // Nghiêng sang phải: ax < 0 -> trọng lực hướng sang phải (+x)
            A.gTarget = {-ev.acceleration.x / 9.81f, ev.acceleration.y / 9.81f};
            float l = Len(A.gTarget);
            if (l > 1.5f) A.gTarget = A.gTarget * (1.5f / l);
        }
    }
}

// ---------- Vòng đời ứng dụng ----------
static bool Active() { return A.surf != EGL_NO_SURFACE && A.focused; }

static void OnCmd(android_app* app, int32_t cmd) {
    switch (cmd) {
        case APP_CMD_INIT_WINDOW:
            if (app->window) InitGL();
            break;
        case APP_CMD_TERM_WINDOW:
            TermGL();
            break;
        case APP_CMD_GAINED_FOCUS:
            A.focused = true;
            A.lastTime = 0;
            SensorsOn();
            break;
        case APP_CMD_LOST_FOCUS:
            A.focused = false;
            SensorsOff();
            if (A.touching) TouchUp();
            break;
        default:
            break;
    }
}

void android_main(android_app* app) {
    A.app = app;
    app->onAppCmd = OnCmd;
    app->onInputEvent = OnInput;

    A.sm = ASensorManager_getInstanceForPackage("com.example.ballphysics");
    if (A.sm) {
        A.accel = ASensorManager_getDefaultSensor(A.sm, ASENSOR_TYPE_ACCELEROMETER);
        A.queue = ASensorManager_createEventQueue(A.sm, ALooper_forThread(),
                                                  LOOPER_ID_USER, nullptr, nullptr);
    }

    while (true) {
        int events = 0;
        android_poll_source* src = nullptr;
        int id;
        while ((id = ALooper_pollOnce(Active() ? 0 : -1, nullptr, &events, (void**)&src)) >= 0) {
            if (id == LOOPER_ID_USER) {
                if (A.queue) DrainSensors();
            } else if (src) {
                src->process(app, src);
            }
            src = nullptr;
            if (app->destroyRequested) break;
        }

        if (app->destroyRequested) {
            SensorsOff();
            if (A.sm && A.queue) ASensorManager_destroyEventQueue(A.sm, A.queue);
            TermGL();
            return;
        }

        if (Active()) {
            double now = NowSec();
            float dt = (A.lastTime == 0) ? (1.0f / 60.0f) : (float)(now - A.lastTime);
            A.lastTime = now;
            dt = std::min(dt, 1.0f / 30.0f);
            Update(dt);
            Draw();
        }
    }
}
