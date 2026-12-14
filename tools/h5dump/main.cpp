// HDF5 结构检查工具：递归打印组与数据集，用来调 CGNS 读取器。
#include "meshview/hdf5_lite.h"

#include <cstdio>
#include <string>
#include <vector>

using namespace mvw;

static void walk(const h5::File& f, const h5::ObjRef& g, int depth) {
    std::vector<std::string> names;
    if (f.children(g, names) != kOk) {
        std::printf("%*s[读取子节点失败]\n", depth * 2, "");
        return;
    }
    for (size_t i = 0; i < names.size(); ++i) {
        h5::ObjRef c;
        std::string path;
        if (!names[i].empty()) {
            // 名字带前导空格是 CGNS 的常态，这里原样拼出来
        }
        // 直接按名字在当前组里找：借用 find 的路径机制需要完整路径，
        // 这里用 children 给出的顺序 + 递归，靠 find 从根找太绕，
        // 所以简单起见只打印名字，深度交给调用方再指定路径。
        std::printf("%*s%s\n", depth * 2, "", names[i].c_str());
    }
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "用法: h5dump_lite <file.h5|cgns> [path]\n");
        return 1;
    }
    h5::File f;
    const Status st = f.open(argv[1]);
    if (st != kOk) {
        std::fprintf(stderr, "打开失败: %s (%s)\n", status_name(st), f.last_error());
        return 2;
    }

    const char* path = (argc > 2) ? argv[2] : "";
    h5::ObjRef o;
    if (!f.find(path, o)) {
        std::fprintf(stderr, "找不到路径: %s\n", path);
        return 3;
    }

    std::printf("== %s ==\n", path[0] ? path : "<root>");
    std::vector<std::string> names;
    f.children(o, names);
    std::printf("children (%d):\n", (int)names.size());
    for (size_t i = 0; i < names.size(); ++i)
        std::printf("  [%2d] |%s|\n", (int)i, names[i].c_str());

    if (argc > 2) {
        std::vector<f64> vf;
        std::vector<i64> vi;
        std::string s;
        if (f.read_i64(o, vi) == kOk && !vi.empty()) {
            std::printf("int64[%d]:", (int)vi.size());
            for (size_t i = 0; i < vi.size() && i < 12; ++i) std::printf(" %lld", (long long)vi[i]);
            std::printf("\n");
        } else if (f.read_f64(o, vf) == kOk && !vf.empty()) {
            std::printf("float64[%d]:", (int)vf.size());
            for (size_t i = 0; i < vf.size() && i < 6; ++i) std::printf(" %g", vf[i]);
            std::printf("\n");
        } else if (f.read_str(o, s) == kOk && !s.empty()) {
            std::printf("string: |%s|\n", s.c_str());
        }
    }
    return 0;
}
