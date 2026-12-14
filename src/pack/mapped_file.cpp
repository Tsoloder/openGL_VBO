// MappedFile 实现：只读映射文件，Windows / POSIX 各一套。
// Windows：UTF-8 路径转宽字符后 CreateFileW → CreateFileMappingA → MapViewOfFile
// POSIX  ：open → fstat → mmap
#include "meshview/pack_io.h"

#include <cstring>
#include <vector>

#if defined(_WIN32)
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#else
#  include <fcntl.h>
#  include <unistd.h>
#  include <sys/mman.h>
#  include <sys/stat.h>
#endif

namespace mvw {

MappedFile::MappedFile()
    : data_(0), size_(0)
#if defined(_WIN32)
    , file_(0), map_(0)
#else
    , fd_(-1)
#endif
{
}

MappedFile::~MappedFile() {
    close();
}

// ---------------------------------------------------------------------------
// Windows：路径是 UTF-8，必须先转成 UTF-16，否则中文路径会失败。
// ---------------------------------------------------------------------------
#if defined(_WIN32)

static HANDLE open_readonly_utf8(const char* path) {
    if (!path || !*path) return INVALID_HANDLE_VALUE;

    int need = ::MultiByteToWideChar(CP_UTF8, 0, path, -1, 0, 0);
    if (need <= 0) return INVALID_HANDLE_VALUE;

    HANDLE h = INVALID_HANDLE_VALUE;
    try {
        std::vector<wchar_t> w((size_t)need);
        if (::MultiByteToWideChar(CP_UTF8, 0, path, -1, &w[0], need) == need) {
            h = ::CreateFileW(&w[0], GENERIC_READ, FILE_SHARE_READ, 0,
                              OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, 0);
        }
    } catch (...) {
        h = INVALID_HANDLE_VALUE;  // 宽字符缓冲分配失败
    }
    return h;
}

void MappedFile::close() {
    if (data_) {
        ::UnmapViewOfFile(data_);
        data_ = 0;
    }
    if (map_) {
        ::CloseHandle(reinterpret_cast<HANDLE>(map_));
        map_ = 0;
    }
    if (file_) {
        ::CloseHandle(reinterpret_cast<HANDLE>(file_));
        file_ = 0;
    }
    size_ = 0;
}

Status MappedFile::open(const char* path) {
    close();  // 重复 open：先释放上一次的映射

    HANDLE h = open_readonly_utf8(path);
    if (h == INVALID_HANDLE_VALUE) return kIoError;

    LARGE_INTEGER li;
    if (!::GetFileSizeEx(h, &li)) {
        ::CloseHandle(h);
        return kIoError;
    }
    if (li.QuadPart <= 0) {
        ::CloseHandle(h);          // 零长度文件无法映射
        return kCorrupt;
    }

    // 最大尺寸传 0：映射整个文件
    HANDLE m = ::CreateFileMappingA(h, 0, PAGE_READONLY, 0, 0, 0);
    if (!m) {
        ::CloseHandle(h);
        return kIoError;
    }

    void* p = ::MapViewOfFile(m, FILE_MAP_READ, 0, 0, 0);
    if (!p) {
        ::CloseHandle(m);
        ::CloseHandle(h);
        return kIoError;
    }

    file_ = reinterpret_cast<void*>(h);
    map_  = reinterpret_cast<void*>(m);
    data_ = p;
    size_ = (u64)li.QuadPart;
    return kOk;
}

// ---------------------------------------------------------------------------
// POSIX
// ---------------------------------------------------------------------------
#else

void MappedFile::close() {
    if (data_) {
        ::munmap(const_cast<void*>(data_), (size_t)size_);
        data_ = 0;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    size_ = 0;
}

Status MappedFile::open(const char* path) {
    close();

    if (!path || !*path) return kInvalidArg;

    int fd = ::open(path, O_RDONLY);
    if (fd < 0) return kIoError;

    struct stat st;
    if (::fstat(fd, &st) != 0) {
        ::close(fd);
        return kIoError;
    }
    if (st.st_size <= 0) {
        ::close(fd);
        return kCorrupt;
    }
    if (sizeof(size_t) < sizeof(u64) && (u64)st.st_size > (u64)(size_t)-1) {
        ::close(fd);               // 32 位进程映射不了这么大的文件
        return kUnsupported;
    }

    void* p = ::mmap(0, (size_t)st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
    if (p == MAP_FAILED) {
        ::close(fd);
        return kIoError;
    }

    fd_   = fd;
    data_ = p;
    size_ = (u64)st.st_size;
    return kOk;
}

#endif

} // namespace mvw