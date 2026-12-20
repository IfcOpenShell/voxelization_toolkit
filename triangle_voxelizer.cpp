#include "operation_progress.h"
#include "triangle_voxelizer.h"
#include "indexed_geometry.h"
#include "triangle_backend.h"
#include "kernels/triangle_layout.h"
#include "storage.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
namespace {
int kernel_size(size_t n) {
    if (n > static_cast<size_t>(std::numeric_limits<int>::max() - 128))
        throw std::runtime_error("Two-pass voxelizer input exceeds 32-bit kernel indexing");
    return static_cast<int>(n);
}
}
struct triangle_voxelizer::implementation {
    std::unique_ptr<triangle_backend> backend;
    explicit implementation(const voxelizer_options& options) {
        if (options.execution_mode != voxelizer_execution_mode::two_pass)
            throw std::invalid_argument("Triangle voxelizer requires the two-pass execution_mode");
        if (options.device < 0) throw std::invalid_argument("Device must be non-negative");
        backend = options.backend == voxelizer_backend::cpu
            ? make_raja_backend(options.device) : make_plugin_backend(options.device);
    }
};
bool triangle_voxelizer_available(voxelizer_backend backend) {
    return backend == voxelizer_backend::cpu || cuda_plugin_available();
}
void require_triangle_voxelizer(voxelizer_backend backend) {
    if (!triangle_voxelizer_available(backend))
        throw std::runtime_error("CUDA plugin unavailable; install voxel_backend_cuda beside the toolkit library or set VOXEL_BACKEND_PATH");
}
triangle_voxelizer::triangle_voxelizer(const voxelizer_options& options) : impl_(new implementation(options)) {}
triangle_voxelizer::~triangle_voxelizer() = default;
void triangle_voxelizer::Convert(std::span<const std::array<std::array<double, 3>, 3>> input,
                                chunked_voxel_storage& storage, double epsilon,
                                const chunked_voxel_storage* domain,
                                voxelization_statistics* statistics) {
    Convert(indexed_triangle_source(input),storage,epsilon,domain,statistics);
}
void triangle_voxelizer::Convert(const indexed_triangle_source& input,
                                chunked_voxel_storage& storage,double epsilon,
                                const chunked_voxel_storage* domain,
                                voxelization_statistics* statistics) {
    if (!std::isfinite(epsilon) || epsilon < 0.) throw std::invalid_argument("Invalid voxelizer epsilon");
    if (storage.base()) throw std::invalid_argument("Two-pass voxelization requires an owning storage, not a bounds view");
    if (domain && (domain->voxel_size() != storage.voxel_size() || domain->chunk_size() != storage.chunk_size()
        || (domain->grid_offset() != storage.grid_offset()).any() || (domain->num_chunks() != storage.num_chunks()).any()))
        throw std::invalid_argument("Two-pass domain must match the output grid");
    if (statistics) *statistics = {};
    auto phase_start = std::chrono::steady_clock::now();
    auto elapsed = [&]() {
        const auto now = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - phase_start).count();
        phase_start = now;
        return ms;
    };
    if (input.empty()) return;
    kernel_size(input.size() * VOXEL_TRIANGLE_VALUES);
    const int cs = kernel_size(storage.chunk_size());
    const auto counts = storage.num_chunks();
    for (int axis = 0; axis < 3; ++axis) kernel_size(storage.extents().get(axis));
    kernel_size(size_t(cs)*cs);
    const size_t bytes_per_chunk = size_t(cs)*cs*((size_t(cs)+7)/8);
    kernel_size(bytes_per_chunk);
    epsilon /= storage.voxel_size();
    if (!std::isfinite(epsilon)) throw std::invalid_argument("Invalid voxelizer epsilon in voxel units");

    // Keep grid-local buffers, but divide before subtracting the integer grid
    // offset. Reconstructing that offset through a floating world origin makes
    // boundary ownership depend on the allocated domain.
    arena_vector<double> triangles;
    triangles.reserve(input.size()*VOXEL_TRIANGLE_VALUES);
    input.for_each([&](const std::array<std::array<double, 3>, 3>& triangle) {
        double anchor[3];
        for (int a=0;a<3;++a) anchor[a]=std::floor(triangle[0][a]/storage.voxel_size());
        for (int i = 0; i < 9; ++i) {
            const double value = triangle[i/3][i%3] / storage.voxel_size() - anchor[i%3];
            if (!std::isfinite(value)) throw std::invalid_argument("Non-finite triangle coordinate");
            triangles.push_back(value);
        }
        for (int a=0;a<3;++a) triangles.push_back(anchor[a]-double(storage.grid_offset().get(a))*double(cs));
    });

    // Broad phase: only enumerate chunks in each triangle's clipped AABB.
    // Sort pairs by chunk to build short, contiguous triangle lists for the fine pass.
    using pair = std::pair<size_t, int>;
    arena_vector<pair> candidates;
    voxel_progress::reporter coarse_progress("coarse", input.size(), 0, .3);
    for (size_t t = 0; t < input.size(); ++t) {
        coarse_progress.update(t);
        size_t lo[3], hi[3];
        bool outside = false;
        for (int a = 0; a < 3; ++a) {
            const double v0 = triangles[VOXEL_TRIANGLE_VALUES*t+a], v1 = triangles[VOXEL_TRIANGLE_VALUES*t+3+a], v2 = triangles[VOXEL_TRIANGLE_VALUES*t+6+a];
            const double offset=triangles[VOXEL_TRIANGLE_VALUES*t+9+a];
            // A boundary-only triangle belongs to the chunk on its positive side.
            const double first = std::floor((offset+std::floor(std::min({v0,v1,v2})-epsilon))/cs);
            const double last = std::floor((offset+std::floor(std::max({v0,v1,v2})+epsilon))/cs);
            if (last < 0. || first >= double(counts.get(a))) { outside = true; break; }
            lo[a] = static_cast<size_t>(std::max(0., first));
            hi[a] = static_cast<size_t>(std::min(double(counts.get(a))-1., last));
        }
        if (outside) continue;
        for (size_t z = lo[2]; z <= hi[2]; ++z)
            for (size_t y = lo[1]; y <= hi[1]; ++y)
                for (size_t x = lo[0]; x <= hi[0]; ++x) {
                    if (domain && !domain->get_chunk(make_vec(x,y,z))) continue;
                    kernel_size((candidates.size()+1)*3);
                    candidates.emplace_back(x + counts.get(0)*(y + counts.get(1)*z), int(t));
                }
    }
    if (candidates.empty()) return;
    std::sort(candidates.begin(), candidates.end());
    auto coordinate = [&](size_t index) {
        return make_vec(index % counts.get(0), (index/counts.get(0)) % counts.get(1),
                        index/(counts.get(0)*counts.get(1)));
    };
    arena_vector<int> ids, origins;
    ids.reserve(candidates.size()); origins.reserve(candidates.size()*3);
    for (const auto& p : candidates) {
        ids.push_back(p.second);
        const auto c = coordinate(p.first)*size_t(cs);
        for (int a = 0; a < 3; ++a) origins.push_back(int(c.get(a)));
    }

    arena_vector<unsigned char> hits(candidates.size());
    const auto candidates_ms = elapsed();
    impl_->backend->coarse(triangles, ids, origins, cs, epsilon, hits);
    const auto coarse_ms = elapsed();
    if (statistics) {
        statistics->candidates_ms = candidates_ms;
        statistics->coarse_ms = coarse_ms;
        statistics->candidate_pairs = candidates.size();
    }
    coarse_progress.finish();
    ids.clear(); origins.clear();
    arena_vector<int> offsets{0};
    arena_vector<vec_n<3, size_t>> active;
    size_t previous = std::numeric_limits<size_t>::max();
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (!hits[i]) continue;
        if (candidates[i].first != previous) {
            if (!active.empty()) offsets.push_back(kernel_size(ids.size()));
            previous = candidates[i].first;
            const auto c = coordinate(previous);
            active.push_back(c);
            for (int a = 0; a < 3; ++a) origins.push_back(int(c.get(a)*cs));
        }
        ids.push_back(candidates[i].second);
    }
    if (active.empty()) return;
    offsets.push_back(kernel_size(ids.size()));
    arena_vector<pair>().swap(candidates);
    arena_vector<unsigned char>().swap(hits);
    ids.shrink_to_fit();
    origins.shrink_to_fit();

    // The only chunk allocation/materialization phase. Domain and chunk addresses
    // are fixed before any voxel-resolution work starts.
    for (const auto& c : active) storage.ensure_continuous_chunk(c);

    // Bound the occupancy staging memory, including for very sparse large domains.
    // The geometry and CSR lists are unchanged across batches.
    const size_t batch_chunks = std::min(voxel_progress::current().sink ? size_t(128) : std::numeric_limits<size_t>::max(),
        std::max(size_t(1), size_t(32*1024*1024)/bytes_per_chunk));
    voxel_progress::reporter detailed_progress("rasterize",active.size(),.3,1);
    const auto allocation_ms = elapsed();
    if (statistics) {
        statistics->allocation_ms = allocation_ms;
        statistics->active_chunks = active.size();
    }
    impl_->backend->prepare_details(ids);
    for (size_t start = 0; start < active.size(); start += batch_chunks) {
        const size_t n = std::min(batch_chunks, active.size()-start);
        arena_vector<int> batch_offsets(offsets.begin()+start, offsets.begin()+start+n+1);
        arena_vector<int> batch_origins(origins.begin()+3*start, origins.begin()+3*(start+n));
        arena_vector<unsigned char> occupancy(n*bytes_per_chunk);
        impl_->backend->detailed(batch_offsets, batch_origins, cs, epsilon, occupancy);
        const auto detailed_ms = elapsed();
        if (statistics) statistics->detailed_ms += detailed_ms;
        for (size_t i = 0; i < n; ++i)
            storage.merge_chunk_occupancy(active[start+i], occupancy.data()+i*bytes_per_chunk);
        const auto import_ms = elapsed();
        if (statistics) statistics->import_ms += import_ms;
        detailed_progress.update(start+n);
    }
}
