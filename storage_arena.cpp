#include "storage_arena.h"
#include <algorithm>
#include <cstdlib>
#include <cstdint>
#include <cerrno>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <system_error>
#ifndef __EMSCRIPTEN__
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif
#endif

namespace {
constexpr size_t mapped_alignment = 16;
struct settings {
    std::mutex mutex;
    std::string directory;
    size_t segment_bytes = 64 * 1024 * 1024;
    std::weak_ptr<storage_arena> arena;
    settings() {
#ifndef __EMSCRIPTEN__
        if (const char* value = std::getenv("VOXEL_STORAGE_DIR"))
            if (*value) directory = std::filesystem::absolute(value).string();
#endif
    }
};
settings& configuration() { static settings value; return value; }
size_t rounded(size_t n, size_t alignment) {
    if (!alignment || (alignment & (alignment - 1))) throw std::invalid_argument("Invalid arena alignment");
    if (n > std::numeric_limits<size_t>::max() - (alignment - 1)) throw std::bad_alloc();
    return (n + alignment - 1) & ~(alignment - 1);
}
}
struct storage_arena::implementation {
    std::string directory;
    size_t segment_bytes;
    std::mutex mutex;
    struct free_block { void* pointer; size_t size; const void* segment; };
    std::vector<free_block> free;
#ifndef __EMSCRIPTEN__
    struct segment {
        std::filesystem::path path;
        char* view = nullptr;
        bool linked = true;
#ifdef _WIN32
        HANDLE file = INVALID_HANDLE_VALUE, mapping = nullptr;
#else
        int file = -1;
#endif
        size_t used = 0, size;
        segment(const std::string& directory, size_t bytes) : size(bytes) {
            // Exclusive creation avoids collisions across threads and processes.
#ifdef _WIN32
            wchar_t name[MAX_PATH];
            if (!GetTempFileNameW(std::filesystem::path(directory).c_str(), L"vxa", 0, name))
                throw std::runtime_error("Cannot create temporary arena file");
            try { path = name; }
            catch (...) { DeleteFileW(name); throw; }
#else
            auto pattern = (std::filesystem::path(directory) / "voxel-arena-XXXXXX").string();
            std::vector<char> name(pattern.begin(), pattern.end()); name.push_back(0);
            file = mkstemp(name.data());
            if (file < 0) throw std::runtime_error("Cannot create temporary arena file");
            try { path = name.data(); }
            catch (...) { close(file); unlink(name.data()); throw; }
#endif
            try {
                if (bytes > size_t(std::numeric_limits<std::ptrdiff_t>::max())) throw std::bad_alloc();
#ifdef _WIN32
                file = CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE,
                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                    OPEN_EXISTING, FILE_FLAG_DELETE_ON_CLOSE | FILE_FLAG_RANDOM_ACCESS, nullptr);
                if (file == INVALID_HANDLE_VALUE)
                    throw std::system_error(GetLastError(),std::system_category(),"Cannot open arena file");
                linked = false; // The kernel owns deletion from this point.
                mapping = CreateFileMappingW(file,nullptr,PAGE_READWRITE,
                    DWORD(uint64_t(bytes)>>32),DWORD(bytes),nullptr);
                if (!mapping) throw std::system_error(GetLastError(),std::system_category(),"Cannot map arena file");
                view = static_cast<char*>(MapViewOfFile(mapping,FILE_MAP_READ | FILE_MAP_WRITE,0,0,bytes));
                if (!view) throw std::system_error(GetLastError(),std::system_category(),"Cannot map arena view");
#else
                if (ftruncate(file,static_cast<off_t>(bytes)))
                    throw std::system_error(errno,std::generic_category(),"Cannot resize arena file");
                void* address = mmap(nullptr,bytes,PROT_READ | PROT_WRITE,MAP_SHARED,file,0);
                if (address == MAP_FAILED)
                    throw std::system_error(errno,std::generic_category(),"Cannot map arena file");
                view = static_cast<char*>(address);
                if (unlink(path.c_str())) throw std::system_error(errno,std::generic_category(),"Cannot unlink arena file");
                linked = false; // The mapping retains the inode without a name.
                close(file); file = -1;
#endif
            } catch (...) { cleanup(); throw; }
        }
        void cleanup() noexcept {
#ifdef _WIN32
            if (view) { UnmapViewOfFile(view); view = nullptr; }
            if (mapping) { CloseHandle(mapping); mapping = nullptr; }
            if (file != INVALID_HANDLE_VALUE) { CloseHandle(file); file = INVALID_HANDLE_VALUE; }
#else
            if (view) { munmap(view,size); view = nullptr; }
            if (file >= 0) { close(file); file = -1; }
#endif
            if (linked) { std::error_code error; std::filesystem::remove(path, error); }
        }
        char* data() const { return view; }
        ~segment() { cleanup(); }
    };
    std::vector<std::unique_ptr<segment>> segments;
#endif
    implementation(const std::string& dir, size_t bytes) : directory(dir), segment_bytes(bytes) {}
};

storage_arena::storage_arena(const std::string& directory, size_t segment_bytes)
    : impl_(new implementation(directory, segment_bytes)) {
    if (!segment_bytes) throw std::invalid_argument("Arena segment size must be positive");
    if (!directory.empty()) {
#ifdef __EMSCRIPTEN__
        throw std::invalid_argument("Mapped storage is unavailable in WASM");
#else
        if (!std::filesystem::is_directory(directory)) throw std::invalid_argument("storage_dir must be an existing directory");
#endif
    }
}
storage_arena::~storage_arena() = default;
bool storage_arena::mapped() const { return !impl_->directory.empty(); }
void* storage_arena::allocate(size_t bytes, size_t alignment) {
    if (!alignment || (alignment & (alignment - 1))) throw std::invalid_argument("Invalid arena alignment");
    bytes = rounded(std::max(bytes, size_t(1)), std::max(alignment, mapped_alignment));
    if (!mapped()) return ::operator new(bytes, std::align_val_t(std::max(alignment, alignof(std::max_align_t))));
#ifndef __EMSCRIPTEN__
    if (alignment > mapped_alignment) throw std::invalid_argument("Mapped arena supports alignments up to 16 bytes");
    std::lock_guard<std::mutex> lock(impl_->mutex);
    auto found = std::find_if(impl_->free.begin(), impl_->free.end(), [=](const auto& b) { return b.size >= bytes; });
    if (found != impl_->free.end()) {
        auto block = *found;
        if (block.size == bytes) impl_->free.erase(found);
        else { found->pointer = static_cast<char*>(block.pointer) + bytes; found->size -= bytes; }
        return block.pointer;
    }
    if (impl_->segments.empty() || impl_->segments.back()->size - impl_->segments.back()->used < bytes)
        impl_->segments.emplace_back(std::make_unique<implementation::segment>(impl_->directory, std::max(bytes, impl_->segment_bytes)));
    auto& segment = *impl_->segments.back();
    auto result = segment.data() + segment.used;
    segment.used += bytes;
    return result;
#else
    throw std::invalid_argument("Mapped storage is unavailable in WASM");
#endif
}
void storage_arena::deallocate(void* pointer, size_t bytes, size_t alignment) noexcept {
    if (!pointer) return;
    if (!mapped()) { ::operator delete(pointer, std::align_val_t(std::max(alignment, alignof(std::max_align_t)))); return; }
    // Destruction must remain noexcept even when bookkeeping cannot grow.
    try {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        size_t size = rounded(std::max(bytes, size_t(1)), mapped_alignment);
#ifndef __EMSCRIPTEN__
        const void* owner = nullptr;
        const auto address = reinterpret_cast<uintptr_t>(pointer);
        for (const auto& segment : impl_->segments) {
            const auto begin = reinterpret_cast<uintptr_t>(segment->data());
            if (address >= begin && address - begin < segment->size) { owner = segment.get(); break; }
        }
        // Coalesce within one mapping; adjacent independent mappings are not one
        // C++ allocation and must never become a single returned block.
        for (auto it = impl_->free.begin(); it != impl_->free.end();) {
            auto* p = static_cast<char*>(pointer);
            auto* other = static_cast<char*>(it->pointer);
            if (it->segment == owner && (p + size == other || other + it->size == p)) {
                if (other + it->size == p) pointer = other;
                size += it->size;
                it = impl_->free.erase(it);
                it = impl_->free.begin();
            } else ++it;
        }
        impl_->free.push_back({pointer, size, owner});
#endif
    } catch (...) {} // Unreusable space is still released with the arena.
}
void set_storage_dir(const std::string& directory, size_t segment_bytes) {
    // Validate before replacing the live setting; failure leaves it unchanged.
    const auto absolute = directory.empty() ? std::string{} : std::filesystem::absolute(directory).string();
    storage_arena validation(absolute, segment_bytes);
    auto& config = configuration();
    std::lock_guard<std::mutex> lock(config.mutex);
    config.directory = absolute; config.segment_bytes = segment_bytes; config.arena.reset();
}
std::string get_storage_dir() {
    auto& config = configuration(); std::lock_guard<std::mutex> lock(config.mutex);
    return config.directory;
}
std::shared_ptr<storage_arena> current_storage_arena() {
    auto& config = configuration(); std::lock_guard<std::mutex> lock(config.mutex);
    auto arena = config.arena.lock();
    if (!arena) {
        arena = std::make_shared<storage_arena>(config.directory, config.segment_bytes);
        config.arena = arena;
    }
    return arena;
}
