// 契约头文件：位图选择集
//
// 一亿单元 = 12.5 MB 位图。集合运算是纯按位操作，毫秒级。
// 见设计文档 §16.1。
#pragma once

#include "types.h"

#include <string>

namespace mvw {

enum BoolOp {
    kOpAnd   = 0,
    kOpOr    = 1,
    kOpXor   = 2,
    kOpAndNot= 3    // a & ~b
};

class BitSet {
public:
    BitSet();
    explicit BitSet(u64 nbits);
    BitSet(const BitSet& o);            // 深拷贝，撤销栈要用
    BitSet& operator=(const BitSet& o);
    ~BitSet();

    void   reset(u64 nbits);            // 重新分配并清零
    void   clear_all();
    void   set_all();

    u64    size() const { return nbits_; }
    u64    count() const { return count_; }

    // 全量重算 count_（集合运算后调用，避免增量误差）
    void   recount();

    bool   test(u64 i) const;
    void   set(u64 i, bool v);
    void   flip(u64 i);

    // 底层访问，给上传 TBO 用（每 32 个单元一个 u32）
    u32*       words()       { return words_; }
    const u32* words() const { return words_; }
    u64        word_count() const { return nwords_; }

    void   swap(BitSet& o);

private:
    u64  nbits_;
    u64  nwords_;
    u64  count_;
    u32* words_;
};

// dst = a <op> b，三者元素个数必须一致
Status bitset_combine(BitSet& dst, const BitSet& a, const BitSet& b, BoolOp op);

// 区间内置位的个数（与 count() 等价的范围版，校验用）
u64 bitset_count_range(const BitSet& b, u64 begin, u64 end);

struct SelectionSet {
    std::string name;
    BitSet      bits;
};

} // namespace mvw