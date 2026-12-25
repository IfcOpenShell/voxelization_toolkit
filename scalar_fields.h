#ifndef VOXEL_SCALAR_FIELDS_H
#define VOXEL_SCALAR_FIELDS_H
#include "storage.h"
#include <string>

namespace voxel_scalars {
inline size_t field_index(const voxel_desc_t& type,const std::string& field) {
    if(type==normal_and_curvature_t{}) {
        if(field=="nx" || field=="normal_x") return 0;
        if(field=="ny" || field=="normal_y") return 1;
        if(field=="nz" || field=="normal_z") return 2;
        if(field=="curvature") return 3;
    } else if(type==eigenvalues_t{}) {
        for(size_t i=0;i<3;++i) if(field=="eigenvalue_"+std::to_string(i)) return i;
    } else if(type==bit_t{} || type==voxel_uint8_t{} || type==voxel_uint32_t{} || type==voxel_float32_t{}) {
        if(field=="value") return 0;
    }
    throw std::invalid_argument("Unsupported scalar field '"+field+"' for "+type.name());
}
inline double read(chunked_voxel_storage* grid,const vec_n<3,size_t>& p,size_t field=0) {
    if(grid->has_value_type(normal_and_curvature_t{})) {
        normal_and_curvature_t::storage_type v; grid->Get(p,&v);
        return v.convert<double>().nxyz_curv[field];
    }
    if(grid->has_value_type(eigenvalues_t{})) {
        eigenvalues_t::storage_type v; grid->Get(p,&v); return v.components[field];
    }
    if(grid->has_value_type(voxel_float32_t{})) {
        float v=0; grid->Get(p,&v); return v;
    }
    if(grid->has_value_type(bit_t{})) return grid->Get(p)?1:0;
    if(grid->has_value_type(voxel_uint8_t{})) { uint8_t v=0; grid->Get(p,&v); return v; }
    if(grid->has_value_type(voxel_uint32_t{})) { uint32_t v=0; grid->Get(p,&v); return v; }
    throw std::invalid_argument("Unsupported scalar voxel type");
}
inline void write(chunked_voxel_storage* grid,const vec_n<3,size_t>& p,double number) {
    auto v=voxel_float32_t::storage_type::occupied({float(number)}); grid->Set(p,&v);
}
}
#endif
