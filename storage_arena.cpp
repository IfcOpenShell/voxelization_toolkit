#include "storage_arena.h"
#include <algorithm>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#ifndef __EMSCRIPTEN__
#include <boost/iostreams/device/mapped_file.hpp>
#include <boost/filesystem/path.hpp>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <fcntl.h>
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
        boost::iostreams::mapped_file mapping;
        size_t used = 0, size;
        segment(const std::string& directory, size_t bytes) : size(bytes) {
            // Exclusive creation avoids collisions across threads and processes.
#ifdef _WIN32
            wchar_t name[MAX_PATH];
            if (!GetTempFileNameW(std::filesystem::path(directory).c_str(), L"vxa", 0, name))
                throw std::runtime_error("Cannot create temporary arena file");
            path = name;
#else
            auto pattern = (std::filesystem::path(directory) / "voxel-arena-XXXXXX").string();
            std::vector<char> name(pattern.begin(), pattern.end()); name.push_back(0);
            const int fd = mkstemp(name.data());
            if (fd < 0) throw std::runtime_error("Cannot create temporary arena file");
            close(fd); path = name.data();
#endif
            try {
                if (bytes > size_t(std::numeric_limits<std::ptrdiff_t>::max())) throw std::bad_alloc();
                std::filesystem::resize_file(path, bytes);
                boost::iostreams::basic_mapped_file_params<boost::filesystem::path> params{boost::filesystem::path(path.native())};
                params.flags = boost::iostreams::mapped_file::mapmode::readwrite;
                params.length = bytes;
                mapping.open(params);
                if (!mapping.is_open()) throw std::runtime_error("Cannot map arena file");
            } catch (...) { cleanup(); throw; }
        }
        void cleanup() noexcept {
            try { mapping.close(); } catch (...) {}
            std::error_code error; std::filesystem::remove(path, error);
        }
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
    auto result = segment.mapping.data() + segment.used;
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
            const auto begin = reinterpret_cast<uintptr_t>(segment->mapping.data());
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
