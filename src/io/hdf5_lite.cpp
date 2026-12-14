#include "meshview/hdf5_lite.h"
#include "meshview/pack_io.h"      // 复用 MappedFile

#include <cstdio>
#include <cstring>
#include <cstdlib>

namespace mvw {
namespace h5 {

namespace {

const u64 kUndef = 0xFFFFFFFFFFFFFFFFull;

// ---- 小端读取 ----
inline u16 rd16(const u8* p) { return (u16)(p[0] | ((u16)p[1] << 8)); }
inline u32 rd32(const u8* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}
inline u64 rd64(const u8* p) {
    u64 v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | (u64)p[i];
    return v;
}

// 按字节数读一个无符号整数（HDF5 里很多字段长度由超级块决定）
inline u64 rd_var(const u8* p, int n) {
    u64 v = 0;
    for (int i = n - 1; i >= 0; --i) v = (v << 8) | (u64)p[i];
    return v;
}

// 消息类型
enum {
    kMsgNil          = 0,
    kMsgDataspace    = 1,
    kMsgLinkInfo     = 2,
    kMsgDatatype     = 3,
    kMsgFillValueOld = 4,
    kMsgFillValue    = 5,
    kMsgLink         = 6,
    kMsgExternalData = 7,
    kMsgLayout       = 8,
    kMsgGroupInfo    = 10,
    kMsgFilter       = 11,
    kMsgAttribute    = 12,
    kMsgContinuation = 16,
    kMsgSymbolTable  = 17,
    kMsgAttrInfo     = 21
};

struct Msg {
    int  type;
    u32  size;
    u64  body;     // 文件内绝对偏移
};

// 数据类型
struct DType {
    int  cls;      // 0=定点 1=浮点 3=串
    u32  size;     // 每元素字节数
    bool le;
    DType() : cls(-1), size(0), le(true) {}
};

// 数据布局
struct Layout {
    int  cls;      // 0=紧凑 1=连续 2=分块
    u64  addr;     // 连续存储的地址；分块时是 B-tree v1 地址
    u64  bytes;
    u64  inline_off;  // 紧凑存储：数据在文件内的绝对偏移
    // 分块存储
    int  chunk_rank;      // 实际维度（布局里的维数减 1，最后一维是元素大小）
    int  btree_ndims;     // B-tree 条目里存的偏移个数＝布局的原始维数
    u32  chunk_dim[8];
    u64  elem_size;
    u64  ds_dim[8];       // 数据集自身的维度
    int  ds_rank;
    Layout() : cls(-1), addr(0), bytes(0), inline_off(0),
               chunk_rank(0), btree_ndims(0), elem_size(0), ds_rank(0) {
        for (int i = 0; i < 8; ++i) { chunk_dim[i] = 0; ds_dim[i] = 0; }
    }
};

} // namespace

// ---------------------------------------------------------------------------
struct File::Impl {
    MappedFile file;
    const u8*  base;
    u64        size;
    int        off_size;    // 地址字节数
    int        len_size;    // 长度字节数
    u64        root_addr;
    bool       root_no_sig; // 根组对象头省略了签名（超级块 v0 常见）

    Impl() : base(0), size(0), off_size(8), len_size(8), root_addr(0),
             root_no_sig(false) {}

    // 边界检查后取指针
    const u8* at(u64 off, u64 need) const {
        if (off > size) return 0;
        if (need > size - off) return 0;
        return base + off;
    }

    bool read_obj_messages(u64 addr, std::vector<Msg>& out) const;
    bool parse_region(u64 start, u64 end, std::vector<Msg>& out, int depth) const;
    bool read_continuation(u64 addr, u64 len, std::vector<Msg>& out, int depth) const;
    bool collect_links(u64 group_addr, std::vector<std::string>& names,
                       std::vector<u64>& addrs, std::vector<bool>& is_group) const;
    bool read_heap_links(u64 heap_addr, std::vector<std::string>& names,
                         std::vector<u64>& addrs, std::vector<bool>& is_group) const;
    bool read_heaps_block(u64 addr, bool indirect, std::vector<std::string>& names,
                          std::vector<u64>& addrs, std::vector<bool>& is_group) const;
    // 老式符号表组（超级块 v0 常见）：局部堆 + B-tree v1 + SNOD
    bool read_symbol_table(u64 btree, u64 heap,
                           std::vector<std::string>& names,
                           std::vector<u64>& addrs) const;
    bool walk_group_btree(u64 addr, u64 heap_data,
                          std::vector<std::string>& names,
                          std::vector<u64>& addrs, int depth) const;
    bool read_dataset(const ObjRef& d, DType& dt, u64& count, u64& data_off,
                      Layout& lay) const;
    // 分块存储：遍历 B-tree v1 把块拼到一个连续缓冲里
    bool read_chunked(const Layout& lay, u64 count, const u64* dims, u32 rank,
                      std::vector<u8>& buf) const;
    bool walk_btree(u64 addr, const Layout& lay, int ndims,
                    std::vector<u64>& children, std::vector<u32>& sizes,
                    std::vector<i64>& offs, int depth) const;
};

// 在 [start, end) 区间内顺序解析消息。
// 遇到继续块（Continuation）就递归进去，深度限死防环。
bool File::Impl::parse_region(u64 start, u64 end, std::vector<Msg>& out, int depth) const {
    if (depth > 8) return false;
    u64 q = start;
    while (q + 4 <= end && (bool)out.size() < 4096) {
        const u8* m = at(q, 4);
        if (!m) return false;
        Msg msg;
        msg.type = (int)m[0];
        msg.size = rd16(m + 1);
        msg.body = q + 4;
        if (msg.type == kMsgContinuation) {
            const u8* cc = at(msg.body, (u64)off_size + len_size);
            if (cc) {
                const u64 addr = rd_var(cc, off_size);
                const u64 len  = rd_var(cc + off_size, len_size);
                read_continuation(addr, len, out, depth + 1);
            }
        } else if (msg.type != kMsgNil) {
            out.push_back(msg);
        }
        q = msg.body + msg.size;
    }
    return true;
}

// 继续块：签名 OCHK(4) + 消息区 + 校验和(4)
bool File::Impl::read_continuation(u64 addr, u64 len,
                                  std::vector<Msg>& out, int depth) const {
    const u8* p = at(addr, 4);
    if (!p || len < 12) return false;
    if (std::memcmp(p, "OCHK", 4) != 0) {
        // 少数写入器把继续块写成完整的对象头
        return read_obj_messages(addr, out);
    }
    return parse_region(addr + 4, addr + len - 4, out, depth);
}

// ---------------------------------------------------------------------------
// 老式符号表组。HDF5 1.8 兼容模式（很多工具默认）用它存子节点。
// 结构：组对象头里的 Symbol Table 消息 → 局部堆（名字）+ B-tree v1（索引）
//       → 叶节点 SNOD里是（名字偏移，子对象头地址）对。
// ---------------------------------------------------------------------------
bool File::Impl::walk_group_btree(u64 addr, u64 heap_data,
                                 std::vector<std::string>& names,
                                 std::vector<u64>& addrs, int depth) const {
    if (depth > 8) return false;
    const u8* p = at(addr, 8 + (u64)off_size * 2);
    if (!p || std::memcmp(p, "TREE", 4) != 0) return false;

    const u8  ntype = p[4];        // 0 = 组节点
    const u8  level = p[5];
    const u32 used  = rd16(p + 6);
    if (ntype != 0) return false;

    // 头：sig(4) 类型(1) 层数(1) 条目数(2) 左兄(off) 右兄(off) = 8 + 2×off
    u64 q = addr + 8 + (u64)off_size * 2;
    for (u32 e = 0; e < used; ++e) {
        const u8* ep = at(q, (u64)off_size * 2);
        if (!ep) return false;
        q += (u64)off_size;                     // 名字偏移（叶节点自己去 SNOD 里取）
        const u64 child = rd_var(ep + off_size, off_size);
        q += (u64)off_size;

        if (level > 0) {
            if (!walk_group_btree(child, heap_data, names, addrs, depth + 1))
                return false;
            continue;
        }

        // 叶：SNOD
        const u8* s = at(child, 8);
        if (!s || std::memcmp(s, "SNOD", 4) != 0) continue;
        // 注意：SNOD 条目不是简单的（名字偏移 + 对象头）8+8。
        // 实际每条是 名字(off) + 对象头(off) + 缓存类型(4) + 保留(4) + scratch(16)。
        // off=8 时就是 40 字节。而且槽位按 gap 布局，不是顺序数组，
        // 所以直接扫全部 2K 个槽，用内容有效性过滤。
        const u32 entry = (u32)off_size * 2 + 24;
        const u32 slot_bytes = 8 + 2 * 4 * entry;      // K=4
        for (u32 off = 8; off + entry <= slot_bytes; off += entry) {
            const u8* sp = at(child + off, (u64)off_size * 2);
            if (!sp) break;
            const u64 noff = rd_var(sp, off_size);
            const u64 oh   = rd_var(sp + off_size, off_size);
            if (oh == 0 || oh == kUndef || oh >= size) continue;
            const u8* tgt = at(oh, 4);
            if (!tgt) continue;
            // v2 头有 OHDR/OHEA 签名，v1 头没有（首字节是版本号 1）。
            // 只认签名会把“老式符号表组 + 无签名对象头”整组丢空，所以两种都收。
            if (std::memcmp(tgt, "OHDR", 4) != 0 && std::memcmp(tgt, "OHEA", 4) != 0) {
                const u8* tt = at(oh, 2);
                if (!tt || tt[0] != 1) continue;
            }

            const u8* np = at(heap_data + noff, 1);
            if (!np) continue;
            std::string name;
            for (u64 c = 0; c < 512; ++c) {
                const u8* cp = at(heap_data + noff + c, 1);
                if (!cp || *cp == 0) break;
                if (*cp < 0x20 || *cp > 0x7E) { name.clear(); break; }
                name.push_back((char)*cp);
            }
            if (name.empty()) continue;
            bool dup = false;
            for (size_t k = 0; k < addrs.size(); ++k)
                if (addrs[k] == oh) { dup = true; break; }
            if (dup) continue;
            names.push_back(name);
            addrs.push_back(oh);
        }
    }
    return true;
}

bool File::Impl::read_symbol_table(u64 btree, u64 heap,
                                  std::vector<std::string>& names,
                                  std::vector<u64>& addrs) const {
    if (!btree || !heap || btree == kUndef || heap == kUndef) return false;

    // 局部堆：sig(4) 版本(1) 保留(3) 数据段大小(len) 空闲表偏移(len) 数据段地址(off)
    const u8* hp = at(heap, 8);
    if (!hp || std::memcmp(hp, "HEAP", 4) != 0) return false;
    const u64 daddr = rd_var(hp + 8 + (u64)len_size * 2, off_size);
    if (daddr == kUndef || daddr >= size) return false;

    return walk_group_btree(btree, daddr, names, addrs, 0);
}

// 解析对象头，收集所有消息（含继续块）
bool File::Impl::read_obj_messages(u64 addr, std::vector<Msg>& out) const {
    const u8* p = at(addr, 4);
    if (!p) return false;

    // 无签名的 v1 对象头。HDF5 的 v1 头本来就没有签名（OHDR 是 v2 才加的），
    // 因此不只是根组，HDF5 1.6/1.8 兼容模式写出来的文件里所有对象都可能是这种：
    // 版本(1) 保留(1) 消息数(2) 引用计数(4) 头大小(4) 填充(4)，消息从 +16 起。
    const bool signed_hdr = (std::memcmp(p, "OCHK", 4) == 0 ||
                             std::memcmp(p, "OHEA", 4) == 0 ||
                             std::memcmp(p, "OHDR", 4) == 0);
    if (!signed_hdr) {
        const u8* h = at(addr, 16);
        if (!h || h[0] != 1) return false;
        const u32 nmsg = rd16(h + 2);
        u64 q = addr + 16;
        for (u32 i = 0; i < nmsg && (bool)out.size() < 4096; ++i) {
            const u8* m = at(q, 8);
            if (!m) return false;
            Msg msg;
            msg.type = (int)rd16(m);
            msg.size = rd16(m + 2);
            msg.body = q + 8;
            if (msg.type == kMsgContinuation) {
                const u8* c2 = at(msg.body, (u64)off_size + len_size);
                if (c2) {
                    const u64 ca = rd_var(c2, off_size);
                    const u64 cl = rd_var(c2 + off_size, len_size);
                    read_continuation(ca, cl, out, 1);
                }
            } else if (msg.type == kMsgNil) {
                // 忽略
            } else {
                out.push_back(msg);
            }
            q = msg.body + msg.size;
            if (q % 8) q += 8 - (q % 8);
        }
        return true;
    }

    if (std::memcmp(p, "OCHK", 4) == 0) {
        // 不知道长度时按文件尾为界，由内容自身收敛
        return parse_region(addr + 4, size - 4, out, 0);
    }

    if (std::memcmp(p, "OHEA", 4) == 0) {
        // 老式 v1 对象头：消息按 8 字节对齐，类型与长度都是 2 字节
        const u8* h = at(addr, 16);
        if (!h) return false;
        const u32 nmsg = rd16(h + 6);
        u64 q = addr + 16;
        for (u32 i = 0; i < nmsg && (bool)out.size() < 4096; ++i) {
            const u8* m = at(q, 8);
            if (!m) return false;
            Msg msg;
            msg.type = (int)rd16(m);
            msg.size = rd16(m + 2);
            msg.body = q + 8;
            if (msg.type == kMsgContinuation) {
                const u8* c2 = at(msg.body, (u64)off_size + len_size);
                if (c2) {
                    const u64 ca = rd_var(c2, off_size);
                    const u64 cl = rd_var(c2 + off_size, len_size);
                    read_continuation(ca, cl, out, 1);
                }
            } else if (msg.type != kMsgNil) {
                out.push_back(msg);
            }
            q = msg.body + msg.size;
            if (q % 8) q += 8 - (q % 8);
        }
        return true;
    }

    if (std::memcmp(p, "OHDR", 4) != 0) return false;

    // 新式 v2 对象头。消息顺序紧凑排列，不做对齐。
    const u8* h = at(addr, 6);
    if (!h) return false;
    const u8 flags = h[5];
    u64 q = addr + 6;
    if (flags & 0x20) q += 16;              // 四个时间戳
    if (flags & 0x10) q += 4;               // 属性紧凑上限
    const int fsz = 1 << (flags & 0x03);    // 块大小字段宽度
    const u8* c = at(q, (u64)fsz);
    if (!c) return false;
    const u64 chunk = rd_var(c, fsz);
    q += (u64)fsz;
    const u64 end = q + chunk;
    return parse_region(q, end, out, 0);
}

// 从 fractal heap 里把所有稠密链接读出来。
// 只处理直接块（实测样例里 cur_rows=0，单个 512 字节块就装下了）。
// 间接块（FHIB）按行遍历其直接块子节点。
bool File::Impl::read_heaps_block(u64 addr, bool indirect,
                                 std::vector<std::string>& names,
                                 std::vector<u64>& addrs,
                                 std::vector<bool>& is_group) const {
    const u8* p = at(addr, 5);
    if (!p) return false;

    if (indirect) {
        if (std::memcmp(p, "FHIB", 4) != 0) return false;
        // 间接块：取行数与块大小，逐行读直接块地址
        const u8* h = at(addr, 4 + 1 + off_size + len_size + 4);
        if (!h) return false;
        u64 q = addr + 4 + 1 + (u64)off_size + (u64)len_size;
        const u8* nd = at(q, 2);
        if (!nd) return false;
        const u32 nrows = rd16(nd);
        q += 2;
        // 每行有两个偏移数组（块偏移、子块地址），实测样例不会走到这里，
        // 保守起见只处理第一层直接块：按表宽顺序尝试解析 FHDB。
        for (u32 r = 0; r < nrows; ++r) {
            for (int c = 0; c < 4; ++c) {
                const u8* ep = at(q, 8);
                if (!ep) break;
                const u64 child = rd64(ep);
                if (child != kUndef && child != 0) {
                    const u8* sig = at(child, 4);
                    if (sig && std::memcmp(sig, "FHDB", 4) == 0)
                        read_heaps_block(child, false, names, addrs, is_group);
                }
                q += 8;
            }
        }
        return true;
    }

    if (std::memcmp(p, "FHDB", 4) != 0) return false;
    // 直接块：签名(4) + 版本(1) + 堆头地址(off) + 块偏移(len)，之后就是对象区。
    // 校验和在块尾，不在头部（实测字节确认）。
    u64 q = addr + 4 + 1 + (u64)off_size + (u64)len_size;
    const u8* endp = at(q, 1);
    if (!endp) return false;
    // 块内对象一直排到块尾（块大小从堆头知道，这里用“读到签名不匹配或超出文件”为界）
    while (true) {
        const u8* o = at(q, 2);
        if (!o) break;
        // 链接消息体：version(1) flags(1) [创建序 8] 名长(1) 名 地址(8)
        if (o[0] != 1) break;
        const u8 fl = o[1];
        u64 r = q + 2;
        if (fl & 0x04) r += 8;              // 实测：0x04 表示带 8 字节创建序
        const u8* nl = at(r, 1);
        if (!nl) break;
        const u32 name_len = nl[0];
        if (name_len == 0 || name_len > 200) break;
        const u8* nm = at(r + 1, name_len);
        if (!nm) break;
        const u8* ta = at(r + 1 + name_len, (u64)off_size);
        if (!ta) break;
        std::string s((const char*)nm, name_len);
        // 名字必须是可打印字符，否则说明已经走到块尾的填充或校验和上了
        bool printable = true;
        for (u32 k = 0; k < name_len; ++k) {
            const u8 ch = (u8)s[k];
            if (ch < 0x20 || ch > 0x7E) { printable = false; break; }
        }
        if (!printable) break;
        const u64 target = rd_var(ta, off_size);
        // 目标必须是对象头，否则不是有效链接
        const u8* ts = at(target, 4);
        if (!ts) break;
        if (std::memcmp(ts, "OHDR", 4) != 0 && std::memcmp(ts, "OHEA", 4) != 0) break;
        names.push_back(s);
        addrs.push_back(target);
        is_group.push_back(false);
        q = r + 1 + name_len + (u64)off_size;
    }
    return true;
}

bool File::Impl::read_heap_links(u64 heap_addr,
                                std::vector<std::string>& names,
                                std::vector<u64>& addrs,
                                std::vector<bool>& is_group) const {
    // fractal heap 头：只要根块地址与行数
    const u8* p = at(heap_addr, 4);
    if (!p || std::memcmp(p, "FRHP", 4) != 0) return false;

    u64 q = heap_addr + 4 + 1;                 // 版本
    q += 2 + 2;                                // 堆 ID 长度、滤镜长度
    const u8* fl = at(q, 1);
    if (!fl) return false;
    q += 1 + 4;                                // flags、最大对象尺寸
    q += 8;                                    // 下一个 huge 对象 ID
    q += 8;                                    // huge 对象的 B 树地址
    q += 8;                                    // 块内空闲
    q += 8;                                    // 空闲管理器地址
    q += 8;                                    // 已管理空间
    q += 8;                                    // 已分配空间
    q += 8;                                    // 直接块迭代器偏移
    q += 8;                                    // 管理对象数
    q += 8 + 8;                                // huge 尺寸与个数
    q += 8 + 8;                                // tiny 尺寸与个数
    q += 2;                                    // 表宽
    q += 8;                                    // 起始块大小
    q += 8;                                    // 最大直接块大小
    q += 2;                                    // 堆最大位数
    q += 2;                                    // 根间接块起始行数
    const u8* ra = at(q, (u64)off_size);
    if (!ra) return false;
    const u64 root = rd_var(ra, off_size);
    q += (u64)off_size;
    const u8* nr = at(q, 2);
    if (!nr) return false;
    const u32 rows = rd16(nr);

    return read_heaps_block(root, rows > 0, names, addrs, is_group);
}

bool File::Impl::collect_links(u64 group_addr,
                              std::vector<std::string>& names,
                              std::vector<u64>& addrs,
                              std::vector<bool>& is_group) const {
    std::vector<Msg> msgs;
    if (!read_obj_messages(group_addr, msgs)) return false;

    u64 heap = kUndef;
    bool has_linkinfo = false;
    u64 symtab_btree = kUndef, symtab_heap = kUndef;
    bool has_symtab = false;

    for (size_t i = 0; i < msgs.size(); ++i) {
        const Msg& m = msgs[i];
        if (m.type == kMsgLink) {
            const u8* b = at(m.body, m.size);
            if (!b || m.size < 3) continue;
            // Link 消息：version(1) flags(1) [类型] [创建序] [字符集] 名长 名 地址
            const u8 ver = b[0];
            const u8 fl = b[1];
            u64 r = 2;
            if (ver >= 2 && (fl & 0x08)) r += 1;        // 链接类型
            if (fl & 0x04) r += 8;                      // 创建序
            if (fl & 0x10) r += 1;                      // 字符集
            if (r >= m.size) continue;
            const u32 name_len = b[r];
            if (r + 1 + name_len > m.size) continue;
            std::string s((const char*)(b + r + 1), name_len);
            u64 t = r + 1 + name_len;
            if (t + (u64)off_size > m.size) continue;
            const u64 target = rd_var(b + t, off_size);
            names.push_back(s);
            addrs.push_back(target);
            is_group.push_back(false);
        } else if (m.type == kMsgSymbolTable) {
            const u8* b = at(m.body, m.size);
            if (!b || m.size < (u32)(off_size * 2)) continue;
            symtab_btree = rd_var(b, off_size);
            symtab_heap  = rd_var(b + off_size, off_size);
            has_symtab = true;
        } else if (m.type == kMsgLinkInfo) {
            const u8* b = at(m.body, m.size);
            if (!b || m.size < 18) continue;
            const u8 fl = b[1];
            u64 r = 2;
            if (fl & 0x01) r += 8;      // 最大创建序
            if (r + (u64)off_size > m.size) continue;
            heap = rd_var(b + r, off_size);
            has_linkinfo = true;
        }
    }

    if (has_linkinfo && heap != kUndef && heap != 0) {
        std::vector<std::string> hn;
        std::vector<u64> ha;
        std::vector<bool> hg;
        if (read_heap_links(heap, hn, ha, hg)) {
            for (size_t i = 0; i < hn.size(); ++i) {
                names.push_back(hn[i]);
                addrs.push_back(ha[i]);
                is_group.push_back(hg[i]);
            }
        }
    }

    // 老式符号表组：子节点在局部堆 + B-tree 里
    if (has_symtab && symtab_btree != kUndef && symtab_heap != kUndef) {
        std::vector<std::string> sn;
        std::vector<u64> sa;
        if (read_symbol_table(symtab_btree, symtab_heap, sn, sa)) {
            for (size_t i = 0; i < sn.size(); ++i) {
                names.push_back(sn[i]);
                addrs.push_back(sa[i]);
                is_group.push_back(false);
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// 分块存储（layout class 2）
// HDF5 的块用 B-tree v1 索引：节点头 TREE + 类型 + 层数 + 条目，
// 叶节点的 child 就是块数据地址。
// ---------------------------------------------------------------------------
bool File::Impl::walk_btree(u64 addr, const Layout& lay, int ndims,
                           std::vector<u64>& children, std::vector<u32>& sizes,
                           std::vector<i64>& offs, int depth) const {
    if (depth > 8) return false;
    const u8* p = at(addr, 24);
    if (!p || std::memcmp(p, "TREE", 4) != 0) return false;

    const u8  ntype = p[4];
    const u8  level = p[5];
    const u32 used  = rd16(p + 6);
    if (ntype != 1) return false;      // 只要“原始数据块”类型的树

    u64 q = addr + 24;
    for (u32 e = 0; e < used; ++e) {
        const u8* ent = at(q, 8 + (u64)ndims * 8 + (u64)off_size);
        if (!ent) return false;
        const u32 csz  = rd32(ent);
        const u32 mask = rd32(ent + 4);
        (void)mask;
        const u64* unused = 0; (void)unused;
        q += 8;
        // 块偏移：ndims 个有符号整数（每块全部存，供拼装时定位）
        for (int k = 0; k < ndims; ++k) {
            const u8* op = at(q, 8);
            if (!op) return false;
            offs.push_back((i64)rd64(op));
            q += 8;
        }
        const u8* cp = at(q, (u64)off_size);
        if (!cp) return false;
        const u64 child = rd_var(cp, off_size);
        q += (u64)off_size;

        if (level > 0) {
            if (!walk_btree(child, lay, ndims, children, sizes, offs, depth + 1))
                return false;
        } else {
            children.push_back(child);
            sizes.push_back(csz);
        }
    }
    return true;
}

// 把分块拼成连续缓冲。
// 按块偏移把块内的元素摆到对应位置；未覆盖的部分保持零。
bool File::Impl::read_chunked(const Layout& lay, u64 count, const u64* dims, u32 rank,
                             std::vector<u8>& buf) const {
    const u64 esz = lay.elem_size ? lay.elem_size : 1;
    try {
        buf.assign((size_t)(count * esz), 0);
    } catch (...) {
        return false;
    }
    if (lay.addr == kUndef || lay.addr == 0) return true;   // 全零（未写入）

    std::vector<u64> children;
    std::vector<u32> sizes;
    std::vector<i64> offs;
    if (!walk_btree(lay.addr, lay, lay.btree_ndims ? lay.btree_ndims : (int)rank,
                    children, sizes, offs, 0)) return false;

    for (size_t c = 0; c < children.size(); ++c) {
        const u64 caddr = children[c];
        u32 csize = sizes[c];
        // 本块覆盖的元素数：各维取块大小与剩余量的较小值
        u64 base = 0;
        u64 nchunk = 1;
        {
            const size_t per = (size_t)(lay.btree_ndims > 0 ? lay.btree_ndims : (int)rank);
            u64 stride = 1;
            for (int k = (int)rank - 1; k >= 0; --k) {
                const size_t idx = c * per + (size_t)k;
                const i64 o = (idx < offs.size()) ? offs[idx] : 0;
                const u64 off = (u64)(o > 0 ? o : 0);
                const u64 room = (dims[k] > off) ? (dims[k] - off) : 0;
                u64 n = lay.chunk_dim[k] ? lay.chunk_dim[k] : room;
                if (n > room) n = room;
                base += off * stride;
                nchunk *= n;
                stride *= dims[k];
            }
        }
        const u64 chunk_bytes = nchunk * esz;
        if (csize == 0 || csize > chunk_bytes) csize = (u32)chunk_bytes;
        const u8* src = at(caddr, csize);
        if (!src) continue;

        const u64 total = count * esz;
        const u64 dst_off = base * esz;
        if (dst_off >= total) continue;
        u64 n = total - dst_off;
        if (n > csize) n = csize;
        if (n) std::memcpy(&buf[(size_t)dst_off], src, (size_t)n);
    }
    return true;
}

// 读数据集的四元组：类型、元素数、数据位置、布局
bool File::Impl::read_dataset(const ObjRef& d, DType& dt, u64& count,
                              u64& data_off, Layout& lay) const {
    std::vector<Msg> msgs;
    if (!read_obj_messages(d.addr, msgs)) return false;

    bool have_dt = false, have_ds = false;
    u64 dims[8] = { 0 };
    u8  d_rank = 0;
    for (size_t i = 0; i < msgs.size(); ++i) {
        const Msg& m = msgs[i];
        const u8* b = at(m.body, m.size);
        if (!b) continue;

        if (m.type == kMsgDatatype && m.size >= 8) {
            // 首字节：低 4 位是版本，高 4 位是类。0=定点 1=浮点 3=串
            dt.cls  = b[0] & 0x0F;
            dt.size = rd32(b + 4);
            // 定点/浮点的类位域第 0 位是字节序（0=小端）
            dt.le = ((b[1] & 0x01) == 0);
            have_dt = true;
        } else if (m.type == kMsgDataspace && m.size >= 4) {
            const u8 ver = b[0];
            const u8 rank = b[1];
            u64 q2 = (ver == 1) ? 8u : 4u;
            count = 1;
            for (u8 k = 0; k < rank; ++k) {
                if (q2 + (u64)len_size > m.size) { count = 0; break; }
                dims[k] = rd_var(b + q2, len_size);
                count *= dims[k];
                q2 += (u64)len_size;
            }
            d_rank = rank;
            have_ds = true;
        } else if (m.type == kMsgLayout && m.size >= 2) {
            const u8 ver = b[0];
            lay.cls = b[1];
            u64 q2 = 2;
            if (lay.cls == 0) {                       // 紧凑
                if (q2 + 2 > m.size) continue;
                const u32 sz = rd16(b + q2);
                q2 += 2;
                lay.bytes = sz;
                lay.inline_off = m.body + q2;
            } else if (lay.cls == 1) {                // 连续
                if (ver == 1 || ver == 2) {
                    q2 = 8;                            // v1/v2 有 5 字节保留 + 维数
                    if (q2 + (u64)off_size > m.size) continue;
                    lay.addr = rd_var(b + q2, off_size);
                    lay.bytes = 0;                     // 由 dataspace × 元素大小推
                } else {
                    if (q2 + (u64)off_size + (u64)len_size > m.size) continue;
                    lay.addr = rd_var(b + q2, off_size);
                    q2 += (u64)off_size;
                    lay.bytes = rd_var(b + q2, len_size);
                }
            } else {
                lay.cls = 2;                           // 分块：需要 B-tree 索引
                if (ver == 3) {
                    // v3：维数(1) 地址(off) 各维块大小(4×ndims)
                    lay.chunk_rank = (int)b[2];
                    lay.btree_ndims = lay.chunk_rank;   // B-tree 用原始维数
                    u64 q3 = 3;
                    if (q3 + (u64)off_size > m.size) continue;
                    lay.addr = rd_var(b + q3, off_size);
                    q3 += (u64)off_size;
                    for (int k = 0; k < lay.chunk_rank && k < 8; ++k) {
                        if (q3 + 4 > m.size) break;
                        lay.chunk_dim[k] = rd32(b + q3);
                        q3 += 4;
                    }
                    // 布局里最后一维是元素大小，实际维度要减 1
                    if (lay.chunk_rank > 0) {
                        lay.elem_size = lay.chunk_dim[lay.chunk_rank - 1];
                        --lay.chunk_rank;
                    }
                }
            }
        }
    }
    if (!have_dt || !have_ds) return false;
    lay.ds_rank = (int)d_rank;
    for (int k = 0; k < (int)d_rank && k < 8; ++k) lay.ds_dim[k] = dims[k];
    if (lay.cls < 0) return false;
    data_off = (lay.cls == 0) ? lay.inline_off : lay.addr;
    if (lay.cls == 1 && lay.bytes == 0) lay.bytes = count * (u64)dt.size;
    return true;
}

// ---------------------------------------------------------------------------
File::File() : impl_(new Impl()), valid_(false) { err_[0] = 0; }

File::~File() { close(); delete impl_; }

void File::close() {
    if (impl_) {
        impl_->file.close();
        impl_->base = 0;
        impl_->size = 0;
    }
    valid_ = false;
}

Status File::open(const char* path) {
    close();
    if (!path) return kInvalidArg;

    const Status st = impl_->file.open(path);
    if (st != kOk) {
        std::snprintf(err_, sizeof(err_), "打开失败: %s", status_name(st));
        return st;
    }
    impl_->base = (const u8*)impl_->file.data();
    impl_->size = impl_->file.size();
    if (!impl_->base || impl_->size < 48) {
        std::snprintf(err_, sizeof(err_), "文件太小");
        return kCorrupt;
    }

    const u8* p = impl_->base;
    if (std::memcmp(p, "\x89HDF\r\n\x1a\n", 8) != 0) {
        std::snprintf(err_, sizeof(err_), "不是 HDF5 文件（可能是 ADF 容器）");
        return kUnsupported;
    }
    const u8 sbver = p[8];
    if (sbver > 3) {
        std::snprintf(err_, sizeof(err_), "超级块版本 %u 不支持", (unsigned)sbver);
        return kUnsupported;
    }

    if (sbver == 0 || sbver == 1) {
        // v0/v1：大小字段在 @13/@14（不是 @9/@10，那是 v2 的布局）
        impl_->off_size = p[13];
        impl_->len_size = p[14];
        if (impl_->off_size != 4 && impl_->off_size != 8) impl_->off_size = 8;
        if (impl_->len_size != 4 && impl_->len_size != 8) impl_->len_size = 8;
        // @24 起：基址、空闲空间、文件尾、驱动信息，然后是根组符号表项
        u64 q = 24;
        if (q + (u64)impl_->off_size * 5 > impl_->size) {
            std::snprintf(err_, sizeof(err_), "超级块被截断");
            return kCorrupt;
        }
        q += (u64)impl_->off_size * 4;   // 跳过四个地址
        q += (u64)impl_->off_size;       // 符号表项里的链接名偏移
        impl_->root_addr = rd_var(p + q, impl_->off_size);
    } else {
        impl_->off_size = p[9];
        impl_->len_size = p[10];
        // v2/v3：基址(off) 扩展(off) 文件尾(off) 根组对象头(off) 校验和(4)
        const u64 q = 12 + (u64)impl_->off_size * 2;
        impl_->root_addr = rd_var(p + q + (u64)impl_->off_size, impl_->off_size);
    }
    if (impl_->root_addr == kUndef || impl_->root_addr >= impl_->size) {
        std::snprintf(err_, sizeof(err_), "根组地址无效");
        return kCorrupt;
    }
    // 根组对象头可能没有签名（超级块 v0 常见），这里先判一下
    {
        const u8* rp = impl_->base + impl_->root_addr;
        const bool has_sig = (std::memcmp(rp, "OHDR", 4) == 0 ||
                              std::memcmp(rp, "OHEA", 4) == 0 ||
                              std::memcmp(rp, "OCHK", 4) == 0);
        impl_->root_no_sig = !has_sig;
    }
    valid_ = true;
    return kOk;
}

ObjRef File::root() const {
    ObjRef r;
    r.addr = impl_->root_addr;
    r.is_group = true;
    return r;
}

Status File::children(const ObjRef& g, std::vector<std::string>& out) const {
    out.clear();
    if (!valid_) return kNotImplemented;
    std::vector<u64> addrs;
    std::vector<bool> isg;
    if (!impl_->collect_links(g.addr, out, addrs, isg)) return kCorrupt;
    // 用 Layout 消息判断每个目标是组还是数据集
    for (size_t i = 0; i < addrs.size(); ++i) {
        std::vector<Msg> msgs;
        bool ds = false;
        if (impl_->read_obj_messages(addrs[i], msgs)) {
            for (size_t k = 0; k < msgs.size(); ++k)
                if (msgs[k].type == kMsgLayout) { ds = true; break; }
        }
        isg[i] = !ds;
    }
    return kOk;
}

bool File::find(const char* path, ObjRef& out) const {
    if (!valid_ || !path) return false;
    ObjRef cur = root();
    const char* p = path;
    while (*p == '/') ++p;
    if (!*p) { out = cur; return true; }

    std::string name;
    while (true) {
        name.clear();
        while (*p && *p != '/') { name.push_back(*p); ++p; }
        if (name.empty()) break;

        std::vector<std::string> names;
        std::vector<u64> addrs;
        std::vector<bool> isg;
        if (!impl_->collect_links(cur.addr, names, addrs, isg)) return false;

        bool hit = false;
        for (size_t i = 0; i < names.size(); ++i) {
            if (names[i] == name) {
                cur.addr = addrs[i];
                hit = true;
                break;
            }
        }
        if (!hit) return false;

        while (*p == '/') ++p;
        if (!*p) break;
    }

    std::vector<Msg> msgs;
    bool ds = false;
    if (impl_->read_obj_messages(cur.addr, msgs)) {
        for (size_t k = 0; k < msgs.size(); ++k)
            if (msgs[k].type == kMsgLayout) { ds = true; break; }
    }
    cur.is_group = !ds;
    out = cur;
    return true;
}

bool File::has(const char* path) const {
    ObjRef o;
    return find(path, o);
}

Status File::read_f64(const ObjRef& d, std::vector<f64>& out) const {
    out.clear();
    DType dt; u64 count = 0, off = 0; Layout lay;
    if (!impl_->read_dataset(d, dt, count, off, lay)) return kCorrupt;
    if (count == 0) return kOk;
    std::vector<u8> staged;
    const u8* p = 0;
    if (lay.cls == 2) {
        // 分块存储：先按 B-tree 把块拼成连续缓冲
        if (!impl_->read_chunked(lay, count, lay.ds_dim, (u32)lay.ds_rank, staged)) {
            std::snprintf(err_, sizeof(err_), "分块存储读取失败");
            return kUnsupported;
        }
        p = staged.empty() ? 0 : staged.data();
    } else {
        p = impl_->at(off, count * (u64)dt.size);
    }
    if (!p) return kCorrupt;

    out.resize((size_t)count);
    if (dt.cls == 1 && dt.size == 8) {
        for (u64 i = 0; i < count; ++i) {
            u64 bits = rd64(p + i * 8);
            f64 v;
            std::memcpy(&v, &bits, 8);
            out[(size_t)i] = v;
        }
    } else if (dt.cls == 1 && dt.size == 4) {
        for (u64 i = 0; i < count; ++i) {
            u32 bits = rd32(p + i * 4);
            f32 v;
            std::memcpy(&v, &bits, 4);
            out[(size_t)i] = (f64)v;
        }
    } else if (dt.cls == 0 && dt.size == 8) {
        for (u64 i = 0; i < count; ++i) out[(size_t)i] = (f64)(i64)rd64(p + i * 8);
    } else if (dt.cls == 0 && dt.size == 4) {
        for (u64 i = 0; i < count; ++i) out[(size_t)i] = (f64)(i32)rd32(p + i * 4);
    } else {
        std::snprintf(err_, sizeof(err_), "数据类型不支持（class=%d size=%u）", dt.cls, dt.size);
        return kUnsupported;
    }
    return kOk;
}

Status File::read_i64(const ObjRef& d, std::vector<i64>& out) const {
    out.clear();
    DType dt; u64 count = 0, off = 0; Layout lay;
    if (!impl_->read_dataset(d, dt, count, off, lay)) return kCorrupt;
    if (count == 0) return kOk;
    std::vector<u8> staged;
    const u8* p = 0;
    if (lay.cls == 2) {
        if (!impl_->read_chunked(lay, count, lay.ds_dim, (u32)lay.ds_rank, staged)) {
            std::snprintf(err_, sizeof(err_), "分块存储读取失败");
            return kUnsupported;
        }
        p = staged.empty() ? 0 : staged.data();
    } else {
        p = impl_->at(off, count * (u64)dt.size);
    }
    if (!p) return kCorrupt;

    out.resize((size_t)count);
    if (dt.cls == 0 && dt.size == 8) {
        for (u64 i = 0; i < count; ++i) out[(size_t)i] = (i64)rd64(p + i * 8);
    } else if (dt.cls == 0 && dt.size == 4) {
        for (u64 i = 0; i < count; ++i) out[(size_t)i] = (i64)(i32)rd32(p + i * 4);
    } else if (dt.cls == 0 && dt.size == 1) {
        for (u64 i = 0; i < count; ++i) out[(size_t)i] = (i64)(std::int8_t)p[i];
    } else if (dt.cls == 0 && dt.size == 2) {
        for (u64 i = 0; i < count; ++i) out[(size_t)i] = (i64)(std::int16_t)rd16(p + i * 2);
    } else {
        std::snprintf(err_, sizeof(err_), "整数类型不支持（class=%d size=%u）", dt.cls, dt.size);
        return kUnsupported;
    }
    return kOk;
}

Status File::read_str(const ObjRef& d, std::string& out) const {
    out.clear();
    DType dt; u64 count = 0, off = 0; Layout lay;
    if (!impl_->read_dataset(d, dt, count, off, lay)) return kCorrupt;
    const u64 bytes = count * (u64)dt.size;
    std::vector<u8> staged;
    const u8* p = 0;
    if (lay.cls == 2) {
        if (!impl_->read_chunked(lay, count, lay.ds_dim, (u32)lay.ds_rank, staged)) return kUnsupported;
        p = staged.empty() ? 0 : staged.data();
    } else {
        p = impl_->at(off, bytes);
    }
    if (!p) return kCorrupt;
    out.assign((const char*)p, (size_t)bytes);
    // CGNS 的字符串是定长补空，去掉尾部零与空格
    while (!out.empty() && (out[out.size() - 1] == '\0' || out[out.size() - 1] == ' '))
        out.erase(out.size() - 1);
    return kOk;
}

Status File::read_f64(const char* path, std::vector<f64>& out) const {
    ObjRef o;
    if (!find(path, o)) return kNotFound;
    return read_f64(o, out);
}

Status File::read_i64(const char* path, std::vector<i64>& out) const {
    ObjRef o;
    if (!find(path, o)) return kNotFound;
    return read_i64(o, out);
}

Status File::read_str(const char* path, std::string& out) const {
    ObjRef o;
    if (!find(path, o)) return kNotFound;
    return read_str(o, out);
}

} // namespace h5
} // namespace mvw
