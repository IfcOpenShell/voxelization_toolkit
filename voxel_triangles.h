#ifndef VOXEL_TRIANGLES_H
#define VOXEL_TRIANGLES_H
#include "voxel_features.h"
#include <array>
#include <vector>
class TopoDS_Shape;
// World coordinates: three XYZ vertices.
#ifdef WITH_OCCT
void append_voxel_triangles(const TopoDS_Shape&, std::vector<std::array<std::array<double, 3>, 3>>&);
#endif
#endif
