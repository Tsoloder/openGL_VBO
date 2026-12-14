// types.h 的实现：状态码名、几何基元、日志、计时
#include "meshview/types.h"

#include <cstdio>
#include <cstring>
#include <cmath>
#include <chrono>

namespace mvw {

const char* status_name(int s) {
    switch (s) {
    case kOk:             return "OK";
    case kInvalidArg:     return "InvalidArgument";
    case kIoError:        return "IoError";
    case kCorrupt:        return "Corrupt";
    case kUnsupported:    return "Unsupported";
    case kOutOfMemory:    return "OutOfMemory";
    case kNotFound:       return "NotFound";
    case kNotImplemented: return "NotImplemented";
    default:              return "Unknown";
    }
}

// ---------------------------------------------------------------------------
Vec3f::Vec3f() : x(0), y(0), z(0) {}
Vec3f::Vec3f(f32 x_, f32 y_, f32 z_) : x(x_), y(y_), z(z_) {}

Vec3d::Vec3d() : x(0), y(0), z(0) {}
Vec3d::Vec3d(f64 x_, f64 y_, f64 z_) : x(x_), y(y_), z(z_) {}

BBox3d::BBox3d() { reset(); }

void BBox3d::reset() {
    mn.x = mn.y = mn.z =  1e300;
    mx.x = mx.y = mx.z = -1e300;
}

bool BBox3d::empty() const {
    return mn.x > mx.x || mn.y > mx.y || mn.z > mx.z;
}

void BBox3d::expand(const Vec3d& p) {
    if (p.x < mn.x) mn.x = p.x;
    if (p.y < mn.y) mn.y = p.y;
    if (p.z < mn.z) mn.z = p.z;
    if (p.x > mx.x) mx.x = p.x;
    if (p.y > mx.y) mx.y = p.y;
    if (p.z > mx.z) mx.z = p.z;
}

void BBox3d::expand(const BBox3d& b) {
    if (b.empty()) return;
    expand(b.mn);
    expand(b.mx);
}

Vec3d BBox3d::center() const {
    return Vec3d((mn.x + mx.x) * 0.5, (mn.y + mx.y) * 0.5, (mn.z + mx.z) * 0.5);
}

Vec3d BBox3d::extent() const {
    return Vec3d(mx.x - mn.x, mx.y - mn.y, mx.z - mn.z);
}

f64 BBox3d::radius() const {
    // 空盒不能走公式：mn=+1e300 / mx=-1e300 相减平方会溢出成 inf，
    // 一路传到视锥剔除与 LOD 里就变成“半径无穷大”，判断全部失真。
    if (empty()) return 0.0;
    Vec3d e = extent();
    return 0.5 * std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
}

bool BBox3d::intersects(const BBox3d& o) const {
    if (empty() || o.empty()) return false;
    if (mx.x < o.mn.x || o.mx.x < mn.x) return false;
    if (mx.y < o.mn.y || o.mx.y < mn.y) return false;
    if (mx.z < o.mn.z || o.mx.z < mn.z) return false;
    return true;
}

// ---------------------------------------------------------------------------
static LogFn g_log_fn = 0;

void set_log_fn(LogFn fn) { g_log_fn = fn; }

static int vlog(int level, const char* tag, const char* fmt, va_list ap) {
    char buf[2048];
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n < 0) return n;
    if (g_log_fn) {
        g_log_fn(level, buf);
    } else {
        fprintf(stderr, "[%s] %s\n", tag, buf);
    }
    return n;
}

int log_info(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int r = vlog(0, "info", fmt, ap);
    va_end(ap);
    return r;
}

int log_warn(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int r = vlog(1, "warn", fmt, ap);
    va_end(ap);
    return r;
}

int log_error(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int r = vlog(2, "error", fmt, ap);
    va_end(ap);
    return r;
}

f64 now_seconds() {
    using namespace std::chrono;
    static const steady_clock::time_point t0 = steady_clock::now();
    duration<double> d = steady_clock::now() - t0;
    return d.count();
}

} // namespace mvw