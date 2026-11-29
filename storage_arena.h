#ifndef VOXEL_STORAGE_ARENA_H
#define VOXEL_STORAGE_ARENA_H
#include "voxel_export.h"
#include <cstddef>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <vector>

// Process-wide allocation policy. Empty directory selects the heap. Existing
// allocations retain their original arena. Files are temporary, never reopened.
VOXEL_API void set_storage_dir(const std::string& directory, size_t segment_bytes = 64 * 1024 * 1024);
VOXEL_API std::string get_storage_dir();

class VOXEL_API storage_arena {
    struct implementation;
    std::unique_ptr<implementation> impl_;
public:
    storage_arena(const std::string& directory, size_t segment_bytes);
    ~storage_arena();
    storage_arena(const storage_arena&) = delete;
    storage_arena& operator=(const storage_arena&) = delete;
    void* allocate(size_t bytes, size_t alignment);
    void deallocate(void* pointer, size_t bytes, size_t alignment) noexcept;
    bool mapped() const;
};
VOXEL_API std::shared_ptr<storage_arena> current_storage_arena();

template<class T> struct arena_allocator {
    using value_type = T;
    using propagate_on_container_move_assignment = std::true_type;
    using propagate_on_container_swap = std::true_type;
    std::shared_ptr<storage_arena> arena;
    arena_allocator() : arena(current_storage_arena()) {}
    explicit arena_allocator(std::shared_ptr<storage_arena> owner) : arena(std::move(owner)) {}
    template<class U> arena_allocator(const arena_allocator<U>& other) noexcept : arena(other.arena) {}
    T* allocate(size_t n) {
        if (n > std::numeric_limits<size_t>::max() / sizeof(T)) throw std::bad_array_new_length();
        return static_cast<T*>(arena->allocate(n * sizeof(T), alignof(T)));
    }
    void deallocate(T* p, size_t n) noexcept { arena->deallocate(p, n * sizeof(T), alignof(T)); }
    template<class U> bool operator==(const arena_allocator<U>& other) const noexcept { return arena == other.arena; }
    template<class U> bool operator!=(const arena_allocator<U>& other) const noexcept { return !(*this == other); }
};
template<class T> using arena_vector = std::vector<T, arena_allocator<T>>;
#endif
