// 批量统计
#include "meshview/bvh.h"

#include <cmath>
#include <thread>
#include <new>

namespace mvw {

FieldReduce::FieldReduce()
    : min_value(1e300), max_value(-1e300), sum(0.0), count(0) {}

namespace {

struct Kahan {
    f64 s;
    f64 c;
    Kahan() : s(0.0), c(0.0) {}
    void add(f64 v) {
        const f64 y = v - c;
        const f64 t = s + y;
        c = (t - s) - y;
        s = t;
    }
};

void reduce_range(const f64* v, u64 begin, u64 end, const BitSet* mask, FieldReduce& out) {
    Kahan k;
    f64 mn = 1e300, mx = -1e300;
    u64 n = 0;

    if (mask) {
        for (u64 i = begin; i < end; ++i) {
            if (!mask->test(i)) continue;
            const f64 x = v[i];
            if (x < mn) mn = x;
            if (x > mx) mx = x;
            k.add(x);
            ++n;
        }
    } else {
        for (u64 i = begin; i < end; ++i) {
            const f64 x = v[i];
            if (x < mn) mn = x;
            if (x > mx) mx = x;
            k.add(x);
            ++n;
        }
    }

    out.min_value = n ? mn : 1e300;
    out.max_value = n ? mx : -1e300;
    out.sum = n ? k.s : 0.0;
    out.count = n;
}

} // namespace

FieldReduce reduce_field(const f64* values, u64 n, const BitSet* mask) {
    FieldReduce r;
    if (!values || n == 0) return r;
    if (mask && mask->size() < n) n = mask->size();
    reduce_range(values, 0, n, mask, r);
    return r;
}

FieldReduce reduce_field_parallel(const f64* values, u64 n, const BitSet* mask) {
    if (!values || n == 0) return FieldReduce();
    if (mask && mask->size() < n) n = mask->size();
    if (n < 100000) return reduce_field(values, n, mask);

    unsigned hw = std::thread::hardware_concurrency();
    if (hw == 0) hw = 1;
    if (hw > 8) hw = 8;
    if (hw > n) hw = (unsigned)n;
    if (hw <= 1) return reduce_field(values, n, mask);

    std::vector<FieldReduce> parts;
    std::vector<std::thread> threads;
    try {
        parts.resize(hw);
        threads.reserve(hw);
    } catch (const std::bad_alloc&) {
        return reduce_field(values, n, mask);
    }

    const u64 chunk = (n + hw - 1) / hw;
    for (unsigned t = 0; t < hw; ++t) {
        const u64 b = (u64)t * chunk;
        const u64 e = (b + chunk < n) ? (b + chunk) : n;
        if (b >= e) { parts[t] = FieldReduce(); continue; }
        threads.push_back(std::thread([&, t, b, e]() {
            reduce_range(values, b, e, mask, parts[t]);
        }));
    }
    for (size_t i = 0; i < threads.size(); ++i) threads[i].join();

    FieldReduce r;
    Kahan k;
    u64 total = 0;
    f64 mn = 1e300, mx = -1e300;
    for (unsigned t = 0; t < hw; ++t) {
        if (parts[t].count == 0) continue;
        if (parts[t].min_value < mn) mn = parts[t].min_value;
        if (parts[t].max_value > mx) mx = parts[t].max_value;
        k.add(parts[t].sum);
        total += parts[t].count;
    }
    r.min_value = total ? mn : 1e300;
    r.max_value = total ? mx : -1e300;
    r.sum = total ? k.s : 0.0;
    r.count = total;
    return r;
}

Status histogram_field(const f64* values, u64 n, const BitSet* mask,
                       f64 lo, f64 hi, u32 bins, std::vector<u64>& out_counts) {
    if (!values || bins == 0) return kInvalidArg;
    if (!(hi > lo)) return kInvalidArg;
    if (mask && mask->size() < n) n = mask->size();

    try {
        out_counts.assign(bins, 0);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    const f64 span = hi - lo;
    for (u64 i = 0; i < n; ++i) {
        if (mask && !mask->test(i)) continue;
        const f64 x = values[i];
        if (x < lo || x > hi) continue;
        u32 b = (u32)((x - lo) / span * (f64)bins);
        if (b >= bins) b = bins - 1;
        ++out_counts[b];
    }
    return kOk;
}

} // namespace mvw