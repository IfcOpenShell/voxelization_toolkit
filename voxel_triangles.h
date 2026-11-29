#ifndef VOXEL_TRIANGLES_H
#define VOXEL_TRIANGLES_H
#include "voxel_features.h"
#include <array>
#include <vector>
class TopoDS_Shape;
// World coordinates: three consecutive XYZ vertices.
using voxel_triangle = std::array<double, 9>;
#ifdef WITH_OCCT
void append_voxel_triangles(const TopoDS_Shape&, std::vector<voxel_triangle>&);
#endif
#endif
