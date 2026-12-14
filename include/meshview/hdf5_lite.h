// 只读 HDF5 子集，够读 CGNS 用
//
// 为什么自己写：目标平台是银河麒麟 arm64，且工程一贯零第三方依赖。
// libcgns 可以只开 ADF，但 CGNS 3.1.4 起默认落盘就是 HDF5——
// 实测甲方给的十个样例文件全是 HDF5，ADF-only 构建一个都读不了。
// 静态链 HDF5 会把第三方代码量做得比自研部分还大，交叉编译也麻烦。
//
// 支持范围（按实测样例裁剪出来的最小集）：
//   超级块 v0~v3、对象头 v1/v2、链接消息 + fractal heap 稠密链接、
//   紧凑与连续两种数据布局、定点与浮点与字符串三种数据类型。
// 不支持（遇到会明确返回 kUnsupported，不假装能读）：
//   chunked 布局与滤镜、属性稠密存储、外部链接、符号表样式的老组。
#pragma once

#include "meshview/types.h"

#include <string>
#include <vector>

namespace mvw {
namespace h5 {

// 一个 HDF5 对象的句柄。地址是文件内绝对偏移。
struct ObjRef {
    u64  addr;
    bool is_group;
    ObjRef() : addr(0), is_group(false) {}
};

class File {
public:
    File();
    ~File();

    Status open(const char* path);
    void   close();
    bool   valid() const { return valid_; }
    const char* last_error() const { return err_; }

    // 根组
    ObjRef root() const;

    // 沿 '/' 分隔的路径找子节点。名字里的前后空格是名字的一部分，不 trim。
    bool find(const char* path, ObjRef& out) const;
    bool has(const char* path) const;

    // 列出组的子节点名（保持文件里的存储顺序）
    Status children(const ObjRef& g, std::vector<std::string>& out) const;

    // 读一维数据集。type 不符返回 kUnsupported。
    Status read_f64(const ObjRef& d, std::vector<f64>& out) const;
    Status read_i64(const ObjRef& d, std::vector<i64>& out) const;
    Status read_str(const ObjRef& d, std::string& out) const;

    // 便捷：按路径读
    Status read_f64(const char* path, std::vector<f64>& out) const;
    Status read_i64(const char* path, std::vector<i64>& out) const;
    Status read_str(const char* path, std::string& out) const;

private:
    File(const File&);
    File& operator=(const File&);

    struct Impl;
    Impl* impl_;
    bool  valid_;
    mutable char err_[256];   // const 方法里也要写错误信息
};

} // namespace h5
} // namespace mvw
