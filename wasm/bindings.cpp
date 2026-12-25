#include "voxec.h"
#include <emscripten/emscripten.h>
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_map>
#include <boost/algorithm/string.hpp>

// Handwritten, synchronous C boundary. The JS adapter supplies POD buffers and
// JSON scalars; no Embind, SWIG, Clang binding generator, or IfcOpenShell is used.
namespace {
using json=nlohmann::json;
struct entry {
    symbol_value value;
    std::shared_ptr<void> owner;
    uint64_t layout_epoch=0;
    uint64_t bounds_epoch=0;
    bool occupied=false;
    std::array<vec_n<3,size_t>,2> occupied_bounds;
    std::vector<vec_n<3,size_t>> domain_chunks;
    std::vector<size_t> chunk_indices;
};
uint64_t layout_epoch=1;
std::unordered_map<uint32_t,entry> handles;
std::unordered_map<void*,std::weak_ptr<void>> owners;
uint32_t next_handle=1;
std::string response, last_error;

entry& lookup(uint32_t id) {
    auto it=handles.find(id);
    if(it==handles.end()) throw std::invalid_argument("Invalid or disposed WASM handle");
    return it->second;
}
uint32_t store(entry value) {
    if(!next_handle) throw std::overflow_error("WASM handle space exhausted");
    const auto id=next_handle++;
    handles.emplace(id,std::move(value));
    return id;
}
template<class T> std::shared_ptr<void> own(T* pointer) {
    if(!pointer) throw std::runtime_error("Command returned an empty object");
    if(auto existing=owners[pointer].lock()) return existing;
    std::shared_ptr<void> result(pointer,[](void* value){ delete static_cast<T*>(value); });
    owners[pointer]=result;
    return result;
}
struct invocation_lifetime {
    std::vector<std::shared_ptr<void>> geometry;
    ~invocation_lifetime() {
        for(auto& value:geometry) if(value.use_count()==1) owners.erase(value.get());
    }
};
bool permits(const argument_spec& spec,const std::string& type) {
    std::vector<std::string> options;
    boost::split(options,spec.type,boost::is_any_of("|"));
    return std::find(options.begin(),options.end(),type)!=options.end();
}
int integer(const json& value) {
    if(!value.is_number_integer()) throw std::invalid_argument("Expected a 32-bit integer");
    if(value.is_number_unsigned()) {
        auto number=value.get<uint64_t>();
        if(number>uint64_t(INT32_MAX)) throw std::out_of_range("Integer is outside the 32-bit range");
        return int(number);
    }
    auto number=value.get<int64_t>();
    if(number<INT32_MIN || number>INT32_MAX) throw std::out_of_range("Integer is outside the 32-bit range");
    return int(number);
}
void assign(scope_map& scope,const argument_spec& spec,const json& input,invocation_lifetime& lifetime) {
    if(input.is_object() && input.contains("$handle")) {
        const auto id=input.at("$handle").get<uint32_t>();
        auto& stored=lookup(id);
        auto& value=stored.value;
        if((permits(spec,"buffer") && get_value_opt_<binary_buffer>(value))
            || (permits(spec,"voxels") && get_value_opt_<chunked_voxel_storage*>(value))) {
            scope[spec.name]=value;
            if(stored.owner) lifetime.geometry.push_back(stored.owner);
            return;
        }
        throw std::invalid_argument("Handle type mismatch for " + spec.name);
    }
    if(input.is_number_integer() && permits(spec,"integer")) {
        scope[spec.name]=integer(input); return;
    }
    if(input.is_number() && permits(spec,"real")) {
        const auto value=input.get<double>();
        if(!std::isfinite(value)) throw std::invalid_argument("Expected a finite number");
        scope[spec.name]=value; return;
    }
    if(input.is_string() && permits(spec,"string")) {
        scope[spec.name]=function_arg_value_type(input.get<std::string>()); return;
    }
    if(input.is_array() && permits(spec,"sequence")) {
        scope[spec.name]=function_arg_value_type(input.get<std::vector<std::string>>()); return;
    }
    throw std::invalid_argument("Expected " + spec.type + " for argument " + spec.name);
}
json encode_result(const symbol_value& value) {
    if(auto pointer=get_value_opt_<chunked_voxel_storage*>(value))
        return {{"kind","voxels"},{"handle",store({value,own(*pointer)})}};
    if(auto number=get_value_opt_<int>(value)) return {{"kind","value"},{"value",*number}};
    if(auto number=get_value_opt_<double>(value)) return {{"kind","value"},{"value",*number}};
    if(auto text=get_value_opt_<std::string>(value)) return {{"kind","value"},{"value",*text}};
    if(auto sequence=get_value_opt_<std::vector<std::string>>(value)) return {{"kind","value"},{"value",*sequence}};
    if(value.which()==0) return {{"kind","void"}};
    throw std::runtime_error("Unsupported WASM command result type");
}
template<class Work> const char* protect(Work work) noexcept {
    try { response=work().dump(); }
    catch(const std::exception& error) { response=json{{"error",error.what()}}.dump(); }
    catch(...) { response=json{{"error","Unknown WASM command failure"}}.dump(); }
    return response.c_str();
}
chunked_voxel_storage& grid(uint32_t id) {
    auto value=get_value_opt_<chunked_voxel_storage*>(lookup(id).value);
    if(!value || !*value) throw std::invalid_argument("Handle is not a voxel grid");
    return **value;
}
size_t domain_components(const chunked_voxel_storage& value) {
    if(value.has_value_type(bit_t{}) || value.has_value_type(voxel_uint8_t{}) || value.has_value_type(voxel_uint32_t{})) return 1;
    if(value.has_value_type(normal_and_curvature_t{})) return 4;
    if(value.has_value_type(voxel_float32_t{})) return 1;
    if(value.has_value_type(eigenvalues_t{})) return 3;
    throw std::invalid_argument("Unsupported domain value format");
}
uint64_t domain_index(const vec_n<3,size_t>& p,const vec_n<3,size_t>& shape) {
    return (uint64_t(p.get(0))*shape.get(1)+p.get(1))*shape.get(2)+p.get(2);
}
entry& domain_bounds(uint32_t id) {
    auto& cached=lookup(id);
    if(cached.bounds_epoch==layout_epoch) return cached;
    auto& value=grid(id);
    cached.occupied=value.count()!=0;
    if(cached.occupied) cached.occupied_bounds=value.bounds();
    cached.bounds_epoch=layout_epoch;
    return cached;
}
entry& chunk_layout(uint32_t id) {
    auto& cached=lookup(id);
    if(cached.layout_epoch==layout_epoch) return cached;
    auto& value=grid(id);
    const auto shape=value.num_chunks();
    cached.domain_chunks.clear();
    cached.chunk_indices.assign(shape.prod(),std::numeric_limits<size_t>::max());
    for(size_t x=0;x<shape.get(0);++x)
    for(size_t y=0;y<shape.get(1);++y)
    for(size_t z=0;z<shape.get(2);++z) {
        const auto p=make_vec(x,y,z);
        if(!value.get_chunk(p)) continue;
        cached.chunk_indices[domain_index(p,shape)]=cached.domain_chunks.size();
        cached.domain_chunks.push_back(p);
    }
    cached.layout_epoch=layout_epoch;
    return cached;
}
// Copies decoded values in XYZ C order without changing native chunk storage.
size_t copy_domain(chunked_voxel_storage& value,const vec_n<3,size_t>& lo,
                   const vec_n<3,size_t>& shape,void* destination,size_t capacity) {
    const auto components=domain_components(value);
    const size_t scalar_bytes=value.has_value_type(bit_t{}) || value.has_value_type(voxel_uint8_t{}) ? 1 : 4;
    size_t bytes=components*scalar_bytes;
    for(size_t a=0;a<3;++a) {
        const auto n=shape.get(a);
        if(n && bytes>size_t(INT32_MAX)/n) throw std::length_error("Domain buffer exceeds WASM address range");
        bytes*=n;
    }
    if(capacity<bytes) throw std::invalid_argument("Domain buffer is too small");
    if(bytes && !destination) throw std::invalid_argument("Null domain buffer");
    auto* out=static_cast<unsigned char*>(destination);
    const auto hi=lo+shape;
    for(size_t x=lo.get(0);x<hi.get(0);++x)
    for(size_t y=lo.get(1);y<hi.get(1);++y)
    for(size_t z=lo.get(2);z<hi.get(2);++z) {
        const auto p=make_vec(x,y,z);
        if(value.has_value_type(bit_t{})) { *out++=value.Get(p)?1:0; }
        else if(value.has_value_type(voxel_uint8_t{})) { uint8_t v=0;value.Get(p,&v);*out++=v; }
        else if(value.has_value_type(voxel_uint32_t{})) { uint32_t v=0;value.Get(p,&v);std::memcpy(out,&v,4);out+=4; }
        else if(value.has_value_type(voxel_float32_t{})) { float v=0;value.Get(p,&v);std::memcpy(out,&v,4);out+=4; }
        else if(value.has_value_type(eigenvalues_t{})) { eigenvalues_t::storage_type v;value.Get(p,&v);std::memcpy(out,v.components.data(),12);out+=12; }
        else {
            normal_and_curvature_t::storage_type v;value.Get(p,&v);
            const auto decoded=v.convert<float>();
            std::memcpy(out,decoded.nxyz_curv.data(),4*sizeof(float));out+=4*sizeof(float);
        }
    }
    return bytes/scalar_bytes;
}
}

EM_JS(int, progress_enabled, (), { return Module.voxecProgressEnabled ? 1 : 0; });
EM_JS(void, emit_progress, (const char* command, const char* phase, double completed, double total, double fraction), {
    if (Module.voxecProgress) Module.voxecProgress({command: UTF8ToString(command),
        phase: UTF8ToString(phase), completed, total, fraction});
});

extern "C" {
EMSCRIPTEN_KEEPALIVE const char* voxec_commands() {
    return protect([]{
        json result=json::object();
        for(const auto& item:voxel_operation_map::map()) {
            std::unique_ptr<voxel_operation_entry> op(item.second());
            auto args=json::array();
            for(const auto& spec:op->arg_names()) args.push_back({{"name",spec.name},{"type",spec.type},{"required",spec.required}});
            result[item.first]=args;
        }
        return result;
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_invoke(const char* request) {
    return protect([&]{
        // Commands may mutate a grid through any of its handles.
        ++layout_epoch;
        auto input=json::parse(request);
        const auto name=input.at("name").get<std::string>();
        if(name=="free") throw std::invalid_argument("Release objects using dispose()");
        std::unique_ptr<voxel_operation_entry> op(voxel_operation_map::create(name));
        op->silent=true;
        voxel_progress::scope progress_scope(name, progress_enabled() ? voxel_progress::callback([](const voxel_progress::event& e) {
            emit_progress(e.command.c_str(),e.phase.c_str(),e.completed,e.total,e.fraction);
        }) : voxel_progress::callback{});
        voxel_progress::reporter command_progress("command",1);

        scope_map scope;
        scope.functions=nullptr;
        scope["VOXELSIZE"]=.05; scope["CHUNKSIZE"]=16; scope["THREADS"]=1;
        invocation_lifetime lifetime;
        const auto context=input.value("context",json::object());
        for(auto it=context.begin();it!=context.end();++it) {
            const std::string type=it.key()=="VOXELSIZE" ? "real" : "integer";
            if(it.key()!="VOXELSIZE" && it.key()!="CHUNKSIZE" && it.key()!="THREADS")
                throw std::invalid_argument("Unknown context option: " + it.key());
            assign(scope,{false,it.key(),type},it.value(),lifetime);
        }
        if(scope.get_value<int>("THREADS")!=1) throw std::invalid_argument("WASM execution requires THREADS=1");
        const auto args=input.value("args",json::array());
        const auto kwargs=input.value("kwargs",json::object());
        if(!args.is_array() || !kwargs.is_object()) throw std::invalid_argument("Expected an argument array and keyword object");
        const auto& specs=op->arg_names();
        if(args.size()>specs.size()) throw std::invalid_argument("Too many positional arguments");
        std::set<std::string> supplied;
        for(size_t i=0;i<args.size();++i) { assign(scope,specs[i],args[i],lifetime); supplied.insert(specs[i].name); }
        for(auto it=kwargs.begin();it!=kwargs.end();++it) {
            if(supplied.count(it.key())) throw std::invalid_argument("Argument supplied twice: " + it.key());
            auto spec=std::find_if(specs.begin(),specs.end(),[&](const argument_spec& s){return s.name==it.key();});
            if(spec==specs.end()) throw std::invalid_argument("Unknown argument: " + it.key());
            assign(scope,*spec,it.value(),lifetime);
        }
        for(const auto& spec:specs) if(spec.required && !op->argument_supplied(spec,scope))
            throw std::invalid_argument("Missing required argument: " + spec.name);
        auto result=encode_result(op->invoke(scope));
        command_progress.finish();
        return result;
    });
}
EMSCRIPTEN_KEEPALIVE uint32_t voxec_buffer_create(const void* data,size_t size,int scalar) noexcept {
    try {
        if(scalar<int(buffer_scalar::bytes) || scalar>int(buffer_scalar::int32)) throw std::invalid_argument("Unknown buffer type");
        if(size && !data) throw std::invalid_argument("Null buffer with nonzero length");
        auto bytes=std::make_shared<arena_vector<unsigned char>>(size);
        if(size) std::memcpy(bytes->data(),data,size);
        return store({binary_buffer{buffer_scalar(scalar),std::move(bytes)},{}});
    } catch(const std::exception& error) { last_error=error.what(); return 0; }
}
EMSCRIPTEN_KEEPALIVE const char* voxec_last_error() { return last_error.c_str(); }
EMSCRIPTEN_KEEPALIVE void voxec_release(uint32_t id) {
    auto it=handles.find(id);
    if(it==handles.end()) return;
    auto owner=it->second.owner;
    handles.erase(it);
    if(owner && owner.use_count()==1) owners.erase(owner.get());
}
EMSCRIPTEN_KEEPALIVE size_t voxec_live_handles() { return handles.size(); }
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_info(uint32_t id) {
    return protect([&]{
        auto& value=grid(id);
        auto origin=value.origin(); auto extent=value.extents(); auto offset=value.grid_offset();
        json bounds=nullptr;
        if(value.count()) {
            const auto b=value.bounds();
            const auto shift=offset.as<int64_t>()*int64_t(value.chunk_size());
            const auto low=b[0].as<int64_t>()+shift, high=b[1].as<int64_t>()+shift;
            bounds=json::array({json::array({low.get(0),low.get(1),low.get(2)}),
                json::array({high.get(0),high.get(1),high.get(2)})});
        }
        return json{{"voxelSize",value.voxel_size()},{"chunkSize",value.chunk_size()},
            {"occupiedBounds",bounds},
            {"valueType",{{"name",value.value_type().name()},{"bits",value.value_type().get_size_in_bits()}}},
            {"valueBits",value.value_bits()},{"count",value.count()},
            {"origin",{origin.get(0),origin.get(1),origin.get(2)}},
            {"extents",{extent.get(0),extent.get(1),extent.get(2)}},
            {"gridOffset",{offset.get(0),offset.get(1),offset.get(2)}}};
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_has_chunk(uint32_t id,int x,int y,int z) {
    return protect([&]() -> json {
        auto& value=grid(id);
        const auto position=make_vec<int64_t>(x,y,z)-value.grid_offset().as<int64_t>();
        if(!(position>=0).all() || !(position.as<size_t>()<value.num_chunks()).all()) return false;
        return value.get_chunk(position.as<size_t>())!=nullptr;
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_get_domain(uint32_t id,void* destination,size_t capacity) {
    return protect([&]() -> json {
        auto& value=grid(id);
        domain_components(value);
        const auto& cached=domain_bounds(id);
        if(!cached.occupied) return 0;
        const auto b=cached.occupied_bounds;
        return copy_domain(value,b[0],b[1]-b[0]+size_t(1),destination,capacity);
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_get_domain_chunked(uint32_t id,size_t chunk,void* destination,size_t capacity) {
    return protect([&]() -> json {
        auto& value=grid(id);
        const auto& layout=chunk_layout(id);
        if(chunk>=layout.domain_chunks.size())
            throw std::out_of_range("Chunk index outside grid domain");
        const auto position=layout.domain_chunks[chunk];
        const auto cs=value.chunk_size();
        return copy_domain(value,position*cs,make_vec(cs,cs,cs),destination,capacity);
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_domain_chunk_count(uint32_t id) {
    return protect([&]() -> json { return chunk_layout(id).domain_chunks.size(); });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_index(uint32_t id,int x,int y,int z) {
    return protect([&]() -> json {
        auto& value=grid(id);
        const auto& cached=domain_bounds(id);
        if(!cached.occupied) return nullptr;
        const auto b=cached.occupied_bounds;
        const auto local=make_vec<int64_t>(x,y,z)-value.grid_offset().as<int64_t>()*int64_t(value.chunk_size());
        if(!(local>=b[0].as<int64_t>()).all() || !(local<=b[1].as<int64_t>()).all()) return nullptr;
        return domain_index(local.as<size_t>()-b[0],b[1]-b[0]+size_t(1))*domain_components(value);
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_index_chunked(uint32_t id,int x,int y,int z) {
    return protect([&]() -> json {
        auto& value=grid(id);
        const auto cs=value.chunk_size();
        const auto local=make_vec<int64_t>(x,y,z)-value.grid_offset().as<int64_t>()*int64_t(cs);
        if(!(local>=0).all() || !(local.as<size_t>()<value.extents()).all()) return nullptr;
        const auto p=local.as<size_t>(),chunk=p/cs;
        const auto index=chunk_layout(id).chunk_indices[domain_index(chunk,value.num_chunks())];
        if(index==std::numeric_limits<size_t>::max()) return nullptr;
        return json::array({uint64_t(index),
            domain_index(p-chunk*cs,make_vec(cs,cs,cs))*domain_components(value)});
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_get(uint32_t id,int x,int y,int z) {
    return protect([&]() -> json {
        auto& value=grid(id);
        auto position=make_vec<int64_t>(x,y,z)-value.grid_offset().as<int64_t>()*int64_t(value.chunk_size());
        if(!(position>=0).all() || !(position.as<size_t>()<value.extents()).all()) return nullptr;
        auto index=position.as<size_t>();
        if(value.has_value_type(bit_t{})) return value.Get(index);
        if(value.has_value_type(voxel_uint8_t{})) { uint8_t result=0; value.Get(index,&result); return result; }
        if(value.has_value_type(voxel_uint32_t{})) { uint32_t result=0; value.Get(index,&result); return result; }
        if(value.has_value_type(voxel_float32_t{})) { float v=0;value.Get(index,&v);return v; }
        if(value.has_value_type(eigenvalues_t{})) { eigenvalues_t::storage_type v;value.Get(index,&v);if(!v) return nullptr;return json(v.components); }
        if(!value.has_value_type(normal_and_curvature_t{})) throw std::invalid_argument("Unsupported voxel value type");
        normal_and_curvature_t::storage_type result;
        value.Get(index,&result);
        if(!result) return nullptr;
        auto decoded=result.convert<float>();
        return json(decoded.nxyz_curv);
    });
}
// Bulk normal readback avoids one JSON allocation and JS/WASM transition per
// voxel. Coordinates are global voxel indices; normals include curvature.
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_normal_samples(uint32_t id,int32_t* coordinates,float* normals,size_t capacity) {
    return protect([&]() -> json {
        voxel_progress::scope progress_scope("normal_samples",progress_enabled() ? voxel_progress::callback([](const voxel_progress::event& e) {
            emit_progress(e.command.c_str(),e.phase.c_str(),e.completed,e.total,e.fraction);
        }) : voxel_progress::callback{});
        auto& value=grid(id);
        if(!value.has_value_type(normal_and_curvature_t{})) throw std::invalid_argument("normalSamples requires a normal/curvature grid");
        if(capacity < value.count()) throw std::invalid_argument("Sample buffer is too small");
        if(capacity && (!coordinates || !normals)) throw std::invalid_argument("Null sample buffer");
        const auto offset=value.grid_offset().as<int64_t>()*int64_t(value.chunk_size());
        size_t count=0;
        voxel_progress::reporter progress("readback",value.count());
        for(const auto& index:value) {
            const auto global=index.as<int64_t>()+offset;
            for(size_t a=0;a<3;++a) {
                if(global.get(a)<INT32_MIN || global.get(a)>INT32_MAX) throw std::out_of_range("Sample coordinate exceeds int32");
                coordinates[count*3+a]=int32_t(global.get(a));
            }
            normal_and_curvature_t::storage_type packed;
            value.Get(index,&packed);
            const auto decoded=packed.convert<float>();
            std::copy(decoded.nxyz_curv.begin(),decoded.nxyz_curv.end(),normals+count*4);
            progress.update(++count);
        }
        progress.finish();
        return count;
    });
}
EMSCRIPTEN_KEEPALIVE const char* voxec_grid_values_at(uint32_t id,const int32_t* coordinates,uint32_t* values,size_t count) {
    return protect([&]() -> json {
        auto& value=grid(id);
        if(!value.has_value_type(bit_t{}) && !value.has_value_type(voxel_uint8_t{}) && !value.has_value_type(voxel_uint32_t{}))
            throw std::invalid_argument("valuesAt requires a bit or integer grid");
        if(count && (!coordinates || !values)) throw std::invalid_argument("Null coordinate/value buffer");
        voxel_progress::scope progress_scope("values_at",progress_enabled() ? voxel_progress::callback([](const voxel_progress::event& e) {
            emit_progress(e.command.c_str(),e.phase.c_str(),e.completed,e.total,e.fraction);
        }) : voxel_progress::callback{});
        voxel_progress::reporter progress("readback",count);
        const auto offset=value.grid_offset().as<int64_t>()*int64_t(value.chunk_size());
        for(size_t i=0;i<count;++i) {
            progress.update(i);
            const auto local=make_vec<int64_t>(coordinates[i*3],coordinates[i*3+1],coordinates[i*3+2])-offset;
            values[i]=0;
            if(!(local>=0).all() || !(local.as<size_t>()<value.extents()).all()) continue;
            const auto p=local.as<size_t>();
            if(value.has_value_type(bit_t{})) values[i]=value.Get(p)?1U:0U;
            else if(value.has_value_type(voxel_uint8_t{})) {uint8_t v=0;value.Get(p,&v);values[i]=v;}
            else value.Get(p,values+i);
        }
        progress.finish();
        return count;
    });
}
}
