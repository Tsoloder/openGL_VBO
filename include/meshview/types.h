// 契约头文件：基础类型、状态码、几何基元、日志
// 规则：严格 C++11，不抛异常，不用 std::filesystem / std::optional
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdarg>

namespace mvw {

typedef std::uint8_t  u8;
typedef std::uint16_t u16;
typedef std::uint32_t u32;
typedef std::uint64_t u64;
typedef std::int32_t  i32;
typedef std::int64_t  i64;
typedef float         f32;
typedef double        f64;

// ---------------------------------------------------------------------------
// 状态码。所有公开接口返回它，不抛异常。
// ---------------------------------------------------------------------------
enum Status {
    kOk            = 0,
    kInvalidArg    = 1,
    kIoError       = 2,
    kCorrupt       = 3,
    kUnsupported   = 4,
    kOutOfMemory   = 5,
    kNotFound      = 6,
    kNotImplemented= 7
};

const char* status_name(int s);

// ---------------------------------------------------------------------------
// 几何
// ---------------------------------------------------------------------------
struct Vec3f {
    f32 x, y, z;
    Vec3f();
    Vec3f(f32 x_, f32 y_, f32 z_);
};

struct Vec3d {
    f64 x, y, z;
    Vec3d();
    Vec3d(f64 x_, f64 y_, f64 z_);
};

struct BBox3d {
    Vec3d mn, mx;
    BBox3d();
    void reset();                       // 变成空盒
    bool empty() const;
    void expand(const Vec3d& p);
    void expand(const BBox3d& b);
    Vec3d center() const;
    Vec3d extent() const;
    f64 radius() const;                 // 包围球半径
    bool intersects(const BBox3d& o) const;
};

// ---------------------------------------------------------------------------
// 日志。默认输出到 stderr，宿主可替换。
// ---------------------------------------------------------------------------
typedef void (*LogFn)(int level, const char* msg);

void set_log_fn(LogFn fn);
int  log_info(const char* fmt, ...);
int  log_warn(const char* fmt, ...);
int  log_error(const char* fmt, ...);

// 计时（秒，单调时钟）
f64 now_seconds();

} // namespace mvw