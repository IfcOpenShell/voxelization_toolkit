#ifndef VOXEL_BUFFER_VIEW_H
#define VOXEL_BUFFER_VIEW_H
#include <cstddef>
#include <vector>
#include <type_traits>
#include <initializer_list>
// Private, non-owning executor input/output. Ownership stays with the caller.
template<class T> class buffer_view {
    T* pointer_;
    size_t size_;
public:
    // As with span/string_view, callers must keep the referenced input alive.
    // An initializer list passed directly to a synchronous call lives through it.
    template<class U = T, typename std::enable_if<std::is_const<U>::value,int>::type = 0>
    buffer_view(std::initializer_list<typename std::remove_const<T>::type> value)
        : pointer_(value.begin()), size_(value.size()) {}
    buffer_view(T* first, T* last) : pointer_(first), size_(first == last ? 0 : size_t(last-first)) {}
    buffer_view(T* pointer, size_t size) : pointer_(pointer), size_(size) {}
    template<class U, class A, typename std::enable_if<std::is_convertible<U*,T*>::value,int>::type = 0>
    buffer_view(std::vector<U,A>& value) : pointer_(value.data()), size_(value.size()) {}
    template<class U, class A, typename std::enable_if<std::is_convertible<const U*,T*>::value,int>::type = 0>
    buffer_view(const std::vector<U,A>& value) : pointer_(value.data()), size_(value.size()) {}
    T* data() const { return pointer_; }
    size_t size() const { return size_; }
    bool empty() const { return size_ == 0; }
    T& operator[](size_t i) const { return pointer_[i]; }
    T* begin() const { return pointer_; }
    T* end() const { return size_ ? pointer_ + size_ : pointer_; }
};
#endif
