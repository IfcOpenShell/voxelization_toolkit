#include "indexed_geometry.h"
#include "storage.h"
#include "triangle_voxelizer.h"
#include "traversal.h"
#include <cmath>
#include <cstring>
#include <limits>

namespace {
buffer_scalar format(const binary_buffer& buffer,const std::string& name,buffer_scalar fallback) {
    buffer_scalar result = buffer.first == buffer_scalar::bytes ? fallback : buffer.first;
    if (!name.empty()) {
        if (name == "float32") result=buffer_scalar::float32;
        else if (name == "float64") result=buffer_scalar::float64;
        else if (name == "uint8") result=buffer_scalar::uint8;
        else if (name == "uint16") result=buffer_scalar::uint16;
        else if (name == "uint32") result=buffer_scalar::uint32;
        else if (name == "int32") result=buffer_scalar::int32;
        else throw std::invalid_argument("Unknown buffer scalar type: " + name);
        if (buffer.first != buffer_scalar::bytes && buffer.first != result)
            throw std::invalid_argument("Buffer scalar type disagrees with the requested format");
    }
    return result;
}
size_t width(buffer_scalar type) {
    switch(type) {
    case buffer_scalar::uint8: return 1;
    case buffer_scalar::uint16: return 2;
    case buffer_scalar::float64: return 8;
    default: return 4;
    }
}
uint64_t read_unsigned(const unsigned char* data,size_t n) {
    uint64_t result=0;
    for (size_t i=0;i<n;++i) result |= uint64_t(data[i]) << (8*i);
    return result;
}
double coordinate(const unsigned char* data,buffer_scalar type) {
    if (type == buffer_scalar::float32) {
        const uint32_t bits=uint32_t(read_unsigned(data,4));
        float value; std::memcpy(&value,&bits,4); return value;
    }
    const uint64_t bits=read_unsigned(data,8);
    double value; std::memcpy(&value,&bits,8); return value;
}
voxel_desc_t descriptor(const std::string& type) {
    if(type == "bit") return bit_t{};
    if(type == "uint8") return voxel_uint8_t{};
    if(type == "uint32") return voxel_uint32_t{};
    if(type == "normal_curvature") return normal_and_curvature_t{};
    throw std::invalid_argument("Unknown voxel value format: " + type);
}
}
indexed_triangle_range::indexed_triangle_range(std::span<const std::array<std::array<double, 3>, 3>> triangles,size_t first,size_t count)
    : first_(first),count_(count) {
    if(!count || first>triangles.size() || count>triangles.size()-first)
        throw std::invalid_argument("Triangle range is empty or outside the triangle buffer");
    for(int a=0;a<3;++a) {
        lower_[a]=std::numeric_limits<double>::infinity();
        upper_[a]=-std::numeric_limits<double>::infinity();
    }
    for(size_t i=first;i<first+count;++i) for(int v=0;v<3;++v) for(int a=0;a<3;++a) {
        const double value=triangles[i][v][a];
        if(!std::isfinite(value)) throw std::invalid_argument("Non-finite triangle range coordinate");
        lower_[a]=std::min(lower_[a],value);upper_[a]=std::max(upper_[a],value);
    }
}
void validate_indexed_ranges(std::span<const indexed_triangle_range> ranges,size_t triangle_count) {
    size_t end=0;
    for(const auto& range:ranges) {
        if(range.first()!=end || !range.count() || end>triangle_count || range.count()>triangle_count-end)
            throw std::invalid_argument("Triangle ranges must be a contiguous complete partition");
        end+=range.count();
    }
    if(end!=triangle_count) throw std::invalid_argument("Triangle ranges must cover every triangle");
}
arena_vector<indexed_triangle_range> decode_indexed_ranges(const binary_buffer& input,
    std::span<const std::array<std::array<double, 3>, 3>> triangles) {
    std::span<const unsigned char> bytes;
    if(input.second) bytes=*input.second;
    if(input.first!=buffer_scalar::bytes && input.first!=buffer_scalar::uint32)
        throw std::invalid_argument("Triangle ranges require uint32 pairs");
    if(bytes.size()%8) throw std::invalid_argument("Triangle ranges require complete uint32 pairs");
    arena_vector<indexed_triangle_range> ranges;
    ranges.reserve(bytes.size()/8);
    for(size_t offset=0;offset<bytes.size();offset+=8)
        ranges.emplace_back(triangles,size_t(read_unsigned(bytes.data()+offset,4)),
                            size_t(read_unsigned(bytes.data()+offset+4,4)));
    validate_indexed_ranges(ranges,triangles.size());
    return ranges;
}
bool indexed_triangle_range::intersects_domain(const chunked_voxel_storage& domain,double epsilon,
    voxelizer_execution_mode mode) const {
    const auto counts=domain.num_chunks();
    const auto extent=domain.extents();
    const auto cs=domain.chunk_size();
    const double size=domain.voxel_size();
    size_t lo[3],hi[3];
    for(int a=0;a<3;++a) {
        // Outward world-space guard also keeps carried rejections conservative
        // across repeated division of voxel widths and translated coordinates.
        const double magnitude=std::max({1.,std::abs(lower_[a]),std::abs(upper_[a]),std::abs(domain.origin().get(a))});
        const double guard=64*std::numeric_limits<double>::epsilon()*magnitude;
        const double lower=std::nextafter(lower_[a]-guard,-std::numeric_limits<double>::infinity());
        const double upper=std::nextafter(upper_[a]+guard,std::numeric_limits<double>::infinity());
        double first,last;
        if(mode==voxelizer_execution_mode::two_pass) {
            // Match triangle_voxelizer::Convert: normalize first, then epsilon
            // in voxel units, then chunk projection. World-space tests can lose
            // near-face contacts introduced by that normalization.
            const double low=(lower-domain.origin().get(a))/size;
            const double high=(upper-domain.origin().get(a))/size;
            const double e=epsilon/size;
            if(!std::isfinite(low) || !std::isfinite(high) || !std::isfinite(e))
                return true; // Cannot certify rejection; leave validation to the executor.
            first=std::ceil((low-e)/cs)-1.;last=std::floor((high+e)/cs);
        } else {
            // Match rasterize_single_pass, including clipping in voxel units.
            const double low=(lower-domain.origin().get(a)-epsilon)/size;
            const double high=(upper-domain.origin().get(a)+epsilon)/size;
            if(high<0 || low>double(extent.get(a))) return false;
            if(!std::isfinite(low) || !std::isfinite(high))
                return true;
            first=std::floor(std::max(0.,std::ceil(low)-1.)/cs);
            last=std::floor(std::min(double(extent.get(a)-1),std::floor(high))/cs);
        }
        if(last<0 || first>=double(counts.get(a))) return false;
        lo[a]=size_t(std::max(0.,first));hi[a]=size_t(std::min(double(counts.get(a)-1),last));
    }
    // The chunk directory is X-fastest. Null chunks are inactive; allocated
    // zero primitives still belong to the domain and must participate.
    for(size_t z=lo[2];z<=hi[2];++z) for(size_t y=lo[1];y<=hi[1];++y) for(size_t x=lo[0];x<=hi[0];++x)
        if(domain.get_chunk(make_vec(x,y,z))) return true;
    return false;
}
arena_vector<std::array<std::array<double, 3>, 3>> decode_indexed_geometry(const binary_buffer& vertices,
    const binary_buffer& indices,const std::string& vertex_type,const std::string& index_type) {
    std::span<const unsigned char> vertex_bytes, index_bytes;
    if(vertices.second) vertex_bytes=*vertices.second;
    if(indices.second) index_bytes=*indices.second;
    const auto vt=format(vertices,vertex_type,buffer_scalar::float32);
    const auto it=format(indices,index_type,buffer_scalar::uint32);
    if(vt != buffer_scalar::float32 && vt != buffer_scalar::float64)
        throw std::invalid_argument("Vertices require float32 or float64 scalars");
    if(it != buffer_scalar::uint8 && it != buffer_scalar::uint16 && it != buffer_scalar::uint32 && it != buffer_scalar::int32)
        throw std::invalid_argument("Indices require uint8, uint16, uint32 or int32 scalars");
    const auto vw=width(vt), iw=width(it);
    if(vertex_bytes.size()%(3*vw)) throw std::invalid_argument("Vertex buffer must contain complete XYZ triples");
    if(index_bytes.size()%(3*iw)) throw std::invalid_argument("Index buffer must contain complete triangle triples");
    const auto nv=vertex_bytes.size()/(3*vw), nt=index_bytes.size()/(3*iw);
    if(nt > size_t(std::numeric_limits<int>::max()/9)) throw std::length_error("Too many indexed triangles");
    arena_vector<std::array<double,3>> points(nv);
    for(size_t i=0;i<nv;++i) for(size_t axis=0;axis<3;++axis) {
        auto value=coordinate(vertex_bytes.data()+(3*i+axis)*vw,vt);
        if(!std::isfinite(value)) throw std::invalid_argument("Vertex coordinates must be finite");
        points[i][axis]=value;
    }
    arena_vector<std::array<std::array<double, 3>, 3>> triangles(nt);
    for(size_t i=0;i<nt;++i) for(size_t corner=0;corner<3;++corner) {
        const auto index=read_unsigned(index_bytes.data()+(3*i+corner)*iw,iw);
        if((it == buffer_scalar::int32 && index > uint64_t(INT32_MAX)) || index >= nv)
            throw std::out_of_range("Triangle index is outside the vertex buffer");
        triangles[i][corner]=points[size_t(index)];
    }
    return triangles;
}
std::unique_ptr<chunked_voxel_storage> voxelize_indexed_geometry(const binary_buffer& vertices,
    const binary_buffer& indices,const indexed_voxelization_options& options) {
    if(!std::isfinite(options.voxel_size) || options.voxel_size <= 0 || !options.chunk_size
        || options.chunk_size > size_t(std::numeric_limits<int>::max()/128))
        throw std::invalid_argument("Invalid voxel size or chunk size");
    if(options.method != "surface" && options.method != "volume")
        throw std::invalid_argument("Method must be surface or volume");
    const auto grid_scale=options.voxel_size*options.chunk_size;
    const auto padding_distance=options.voxel_size*options.padding;
    if(!std::isfinite(grid_scale) || !std::isfinite(padding_distance))
        throw std::out_of_range("Voxel grid scale or padding exceeds floating-point range");
    auto desc=descriptor(options.type);
    if(options.grid && (options.grid->voxel_size() != options.voxel_size || options.grid->chunk_size() != options.chunk_size))
        throw std::invalid_argument("Indexed bounds template must match voxel and chunk size");
    const auto triangles=decode_indexed_geometry(vertices,indices,options.vertex_type,options.index_type);
    const auto ranges=options.ranges ? decode_indexed_ranges(*options.ranges,triangles)
        : arena_vector<indexed_triangle_range>{};
    std::array<double,3> lower{}, upper{};
    if(!triangles.empty()) {
        lower={triangles[0][0][0],triangles[0][0][1],triangles[0][0][2]}; upper=lower;
        for(const auto& triangle:triangles) for(size_t p=0;p<3;++p) for(size_t a=0;a<3;++a) {
            const auto v=triangle[p][a];
            if(!std::isfinite(v/options.voxel_size) || std::abs(v/options.voxel_size) > double(INT32_MAX/4))
                throw std::out_of_range("Vertex coordinates exceed supported voxel grid indexing");
            lower[a]=std::min(lower[a],v); upper[a]=std::max(upper[a],v);
        }
    }
    if(options.padding > size_t(INT32_MAX/4)) throw std::out_of_range("Voxel padding is too large");
    std::array<size_t,3> dimensions{};
    size_t chunk_slots=1;
    for(size_t a=0;a<3;++a) {
        const auto count=std::ceil((upper[a]-lower[a])/options.voxel_size)+2*options.padding+1;
        if(!std::isfinite(count) || count > double(INT32_MAX/2)) throw std::out_of_range("Indexed mesh bounds are too large");
        dimensions[a]=size_t(count);
        lower[a]-=padding_distance;
        if(!std::isfinite(lower[a]) || !std::isfinite(std::floor(lower[a]/grid_scale)*grid_scale))
            throw std::out_of_range("Indexed mesh origin exceeds floating-point range");
        // The chunk pointer array must fit size_t, including on 32-bit WASM.
        // Allow an extra chunk for the storage constructor's origin alignment.
        const auto chunks=dimensions[a]/options.chunk_size+2;
        if(chunks > std::numeric_limits<size_t>::max()/sizeof(voxel_chunk*)/chunk_slots)
            throw std::length_error("Indexed mesh chunk array exceeds the address space");
        chunk_slots*=chunks;
    }
    auto result=options.grid
        ? std::unique_ptr<chunked_voxel_storage>(options.grid->empty_copy_as(&desc))
        : std::make_unique<chunked_voxel_storage>(lower[0],lower[1],lower[2],options.voxel_size,
            dimensions[0],dimensions[1],dimensions[2],options.chunk_size,desc);
    auto rasterize = [&](std::span<const std::array<std::array<double, 3>, 3>> source,chunked_voxel_storage& target) {
        if(options.execution.execution_mode == voxelizer_execution_mode::single_pass) {
            if(options.execution.backend != voxelizer_backend::cpu || options.execution.device != 0)
                throw std::invalid_argument("single_pass requires CPU execution and device 0");
            rasterize_single_pass(source,target,options.epsilon);
        } else triangle_voxelizer(options.execution).Convert(source,target,options.epsilon);
    };
    if(options.method == "volume" && options.ranges) {
        // Preserve typed surface values; fill groups in bit scratch grids, then
        // union occupancy. Group boundaries come exclusively from the caller.
        if(!result->has_value_type(bit_t{})) rasterize(triangles,*result);
        const voxel_desc_t bit=bit_t{};
        for(const auto& range:ranges) {
            std::unique_ptr<chunked_voxel_storage> surface(result->empty_copy_as(&bit));
            rasterize({triangles.data()+range.first(),range.count()},*surface);
            if(!surface->count()) continue;
            std::unique_ptr<chunked_voxel_storage> filled(
                traversal_voxel_filler_inverse_with_input()(surface.get()));
            for(auto position:*filled) if(!result->Get(position)) result->Set(position);
        }
    } else {
        rasterize(triangles,*result);
        if(options.method == "volume" && result->count()) {
            std::unique_ptr<chunked_voxel_storage> filled(traversal_voxel_filler_inverse_with_input()(result.get()));
            if(result->has_value_type(bit_t{})) result=std::move(filled);
            else for(auto position:*filled) if(!result->Get(position)) result->Set(position);
        }
    }
    return result;
}
