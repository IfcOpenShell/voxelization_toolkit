#include "triangle_backend.h"
#include <RAJA/RAJA.hpp>

#include <stdexcept>
#include <new>
#ifndef VOXEL_CUDA_PLUGIN
#include "storage_arena.h"
#endif

namespace {
#define VOXEL_KERNEL_INLINE RAJA_HOST_DEVICE inline
#include "kernels/triangle_overlap.h"
#undef VOXEL_KERNEL_INLINE

using resource = RAJA::resources::Resource;


// Explicit device buffers; the host chunk storage never enters a device kernel.
template<class T> class buffer {
    resource resource_;
    T* data_;
#ifndef VOXEL_CUDA_PLUGIN
    arena_vector<T> host_;
#endif
public:
    buffer(resource r, size_t size, const T* source = nullptr) : resource_(r), data_(nullptr) {
#ifdef VOXEL_CUDA_PLUGIN
        data_ = r.allocate<T>(size);
#else
        host_.resize(size);
        data_ = host_.data();
#endif
        if (size && !data_) throw std::bad_alloc();
        try { if (source) resource_.memcpy(data_,source,size*sizeof(T)); }
        catch (...) {
#ifdef VOXEL_CUDA_PLUGIN
            resource_.deallocate(data_);
#endif
            throw;
        }
    }
    buffer(resource r, buffer_view<const T> source) : buffer(r,source.size(),source.data()) {}
    ~buffer() {
#ifdef VOXEL_CUDA_PLUGIN
        resource_.deallocate(data_);
#endif
    }
    buffer(const buffer&) = delete;
    buffer& operator=(const buffer&) = delete;
    T* data() const { return data_; }
};
// Named work objects avoid NVCC/MSVC extended-lambda tags in virtual methods.
struct coarse_work {
    const double* t;
    const int *ti, *co;
    unsigned char* out;
    int cs;
    double epsilon;
    RAJA_HOST_DEVICE void operator()(int p) const {
        const double half = .5*cs;
        out[p] = overlaps(t,ti[p],co[3*p]+half,co[3*p+1]+half,co[3*p+2]+half,half+epsilon);
    }
};
struct detailed_work {
    const double* t;
    const int *ti, *co, *off;
    unsigned char* out;
    int cs, bytes_per_chunk;
    double epsilon;
    RAJA_HOST_DEVICE void operator()(int p) const {
        const int chunk = p/bytes_per_chunk, byte = p%bytes_per_chunk;
        const int x = byte%cs, y = (byte/cs)%cs, z0 = (byte/(cs*cs))*8;
        unsigned char mask = 0;
        for (int bit = 0; bit < 8; ++bit) {
            if (z0+bit < cs) {
                for (int i = off[chunk]; i < off[chunk+1]; ++i) {
                    if (overlaps(t,ti[i],co[3*chunk]+x+.5,co[3*chunk+1]+y+.5,
                                 co[3*chunk+2]+z0+bit+.5,.5+epsilon)) {
                        mask |= (1 << bit);
                        break;
                    }
                }
            }
        }
        out[p] = mask;
    }
};

class raja_backend final : public triangle_backend {
    resource resource_;
    std::unique_ptr<buffer<double>> triangles_;
    std::unique_ptr<buffer<int>> ids_;

public:
    template<class Body> void run(int size, Body body) {
        if (!size) return;
        resource_.wait();
        const RAJA::TypedRangeSegment<int> range(0,size);
#ifdef VOXEL_CUDA_PLUGIN
            RAJA::launch<RAJA::LaunchPolicy<RAJA::cuda_launch_t<false>>>(
                resource_.get<RAJA::resources::Cuda>(),
                RAJA::LaunchParams(RAJA::Teams((size+127)/128),RAJA::Threads(128)),
                [=] RAJA_HOST_DEVICE (RAJA::LaunchContext context) {
                    RAJA::loop<RAJA::LoopPolicy<RAJA::cuda_global_thread_x>>(context,range,body);
                });
#else
        RAJA::forall<RAJA::seq_exec>(range,body);
#endif
        resource_.wait();
    }
public:
    explicit raja_backend(int device) : resource_(RAJA::resources::Host()) {
#ifdef VOXEL_CUDA_PLUGIN
        int count = 0;
        if (cudaGetDeviceCount(&count) != cudaSuccess || device < 0 || device >= count)
            throw std::runtime_error("CUDA device is unavailable");
        resource_ = resource(RAJA::resources::Cuda(-1,device));
#else
        if (device != 0) throw std::invalid_argument("CPU execution requires device 0");
#endif
    }
    void coarse(buffer_view<const double> triangles, buffer_view<const int> ids,
                buffer_view<const int> origins, int cs, double epsilon,
                buffer_view<unsigned char> hits) override {
        triangles_ = std::make_unique<buffer<double>>(resource_,triangles);
        buffer<int> triangle_ids(resource_,ids), chunk_origins(resource_,origins);
        buffer<unsigned char> output(resource_,hits.size());
        const auto t = triangles_->data();
        const auto ti = triangle_ids.data(), co = chunk_origins.data();
        const auto out = output.data();
        run(int(hits.size()),coarse_work{t,ti,co,out,cs,epsilon});
        resource_.memcpy(hits.data(),out,hits.size());
        resource_.wait();
    }
    void prepare_details(buffer_view<const int> ids) override {
        ids_ = std::make_unique<buffer<int>>(resource_,ids);
    }
    void detailed(buffer_view<const int> offsets, buffer_view<const int> origins,
                  int cs, double epsilon, buffer_view<unsigned char> occupancy) override {
        buffer<int> chunk_offsets(resource_,offsets), chunk_origins(resource_,origins);
        buffer<unsigned char> output(resource_,occupancy.size());
        const auto t = triangles_->data();
        const auto ti = ids_->data(), co = chunk_origins.data(), off = chunk_offsets.data();
        const auto out = output.data();
        const int bytes_per_chunk = cs*cs*((cs+7)/8);
        run(int(occupancy.size()),detailed_work{t,ti,co,off,out,cs,bytes_per_chunk,epsilon});
        resource_.memcpy(occupancy.data(),out,occupancy.size());
        resource_.wait();
    }
};
}
std::unique_ptr<triangle_backend> make_raja_backend(int device) {
    return std::make_unique<raja_backend>(device);
}
