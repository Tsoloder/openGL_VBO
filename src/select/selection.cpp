// 位图选择集
#include "meshview/selection.h"

#include <cstring>
#include <new>

namespace mvw {

namespace {
inline u32 popcount32(u32 v) {
    v = v - ((v >> 1) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    v = (v + (v >> 4)) & 0x0F0F0F0Fu;
    return (v * 0x01010101u) >> 24;
}
} // namespace

BitSet::BitSet() : nbits_(0), nwords_(0), count_(0), words_(0) {}

BitSet::BitSet(u64 nbits) : nbits_(0), nwords_(0), count_(0), words_(0) {
    reset(nbits);
}

BitSet::BitSet(const BitSet& o) : nbits_(0), nwords_(0), count_(0), words_(0) {
    if (o.nwords_ > 0 && o.words_) {
        words_ = new (std::nothrow) u32[(size_t)o.nwords_];
        if (words_) {
            std::memcpy(words_, o.words_, (size_t)o.nwords_ * sizeof(u32));
            nbits_  = o.nbits_;
            nwords_ = o.nwords_;
            count_  = o.count_;
        }
    }
}

BitSet& BitSet::operator=(const BitSet& o) {
    if (this == &o) return *this;
    u32* nw = 0;
    if (o.nwords_ > 0 && o.words_) {
        nw = new (std::nothrow) u32[(size_t)o.nwords_];
        if (!nw) return *this;
        std::memcpy(nw, o.words_, (size_t)o.nwords_ * sizeof(u32));
    }
    delete[] words_;
    words_  = nw;
    nbits_  = o.nbits_;
    nwords_ = o.nwords_;
    count_  = nw ? o.count_ : 0;
    return *this;
}

BitSet::~BitSet() {
    delete[] words_;
    words_ = 0;
}

void BitSet::reset(u64 nbits) {
    delete[] words_;
    words_ = 0;
    nbits_ = nbits;
    nwords_ = (nbits + 31) / 32;
    count_ = 0;
    if (nwords_ > 0) {
        words_ = new (std::nothrow) u32[(size_t)nwords_];
        if (words_) std::memset(words_, 0, (size_t)nwords_ * sizeof(u32));
        else        nwords_ = 0;
    }
}

void BitSet::clear_all() {
    if (words_) std::memset(words_, 0, (size_t)nwords_ * sizeof(u32));
    count_ = 0;
}

void BitSet::set_all() {
    if (!words_) return;
    std::memset(words_, 0xFF, (size_t)nwords_ * sizeof(u32));
    const u32 rem = (u32)(nbits_ & 31u);
    if (rem) words_[nwords_ - 1] = (1u << rem) - 1u;
    count_ = nbits_;
}

bool BitSet::test(u64 i) const {
    if (i >= nbits_ || !words_) return false;
    return ((words_[i >> 5] >> (i & 31u)) & 1u) != 0;
}

void BitSet::set(u64 i, bool v) {
    if (i >= nbits_ || !words_) return;
    const u64 w = i >> 5;
    const u32 b = 1u << (i & 31u);
    const bool cur = (words_[w] & b) != 0;
    if (v && !cur)      { words_[w] |= b;  ++count_; }
    else if (!v && cur) { words_[w] &= ~b; --count_; }
}

void BitSet::flip(u64 i) {
    if (i >= nbits_ || !words_) return;
    const u64 w = i >> 5;
    const u32 b = 1u << (i & 31u);
    words_[w] ^= b;
    if (words_[w] & b) ++count_;
    else               --count_;
}

void BitSet::recount() {
    u64 c = 0;
    for (u64 i = 0; i < nwords_; ++i) c += (u64)popcount32(words_[i]);
    count_ = c;
}

void BitSet::swap(BitSet& o) {
    u64 t;
    u32* p;
    t = nbits_;  nbits_  = o.nbits_;  o.nbits_  = t;
    t = nwords_; nwords_ = o.nwords_; o.nwords_ = t;
    t = count_;  count_  = o.count_;  o.count_  = t;
    p = words_;  words_  = o.words_;  o.words_  = p;
}

// ---------------------------------------------------------------------------
Status bitset_combine(BitSet& dst, const BitSet& a, const BitSet& b, BoolOp op) {
    if (a.size() != b.size() || a.size() != dst.size()) return kInvalidArg;
    if (a.word_count() == 0) return kOk;

    u32* d = dst.words();
    const u32* pa = a.words();
    const u32* pb = b.words();
    const u64 nw = a.word_count();

    for (u64 i = 0; i < nw; ++i) {
        switch (op) {
        case kOpAnd:    d[i] = pa[i] & pb[i];  break;
        case kOpOr:     d[i] = pa[i] | pb[i];  break;
        case kOpXor:    d[i] = pa[i] ^ pb[i];  break;
        case kOpAndNot: d[i] = pa[i] & ~pb[i]; break;
        default: return kInvalidArg;
        }
    }

    const u32 rem = (u32)(a.size() & 31u);
    if (rem) d[nw - 1] &= (1u << rem) - 1u;

    dst.recount();
    return kOk;
}

u64 bitset_count_range(const BitSet& b, u64 begin, u64 end) {
    if (begin >= end || begin >= b.size()) return 0;
    if (end > b.size()) end = b.size();

    const u32* w = b.words();
    if (!w) return 0;

    u64 c = 0;
    u64 i = begin;

    while (i < end && (i & 31u) != 0) {
        if (b.test(i)) ++c;
        ++i;
    }
    while (i + 32 <= end) {
        c += (u64)popcount32(w[i >> 5]);
        i += 32;
    }
    while (i < end) {
        if (b.test(i)) ++c;
        ++i;
    }
    return c;
}

} // namespace mvw