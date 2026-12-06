#include "voxel_triangles.h"
#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <Poly_Triangulation.hxx>
#include <stdexcept>
void append_voxel_triangles(const TopoDS_Shape& shape, std::vector<std::array<std::array<double, 3>, 3>>& result) {
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        const auto face = TopoDS::Face(exp.Current());
        TopLoc_Location location;
        const auto mesh = BRep_Tool::Triangulation(face, location);
        if (mesh.IsNull()) throw std::runtime_error("Triangle voxelization requires triangulated faces; mesh the shape first");
        for (int i = 1; i <= mesh->NbTriangles(); ++i) {
            int nodes[3];
            mesh->Triangle(i).Get(nodes[0], nodes[1], nodes[2]);
            std::array<std::array<double, 3>, 3> triangle;
            for (int j = 0; j < 3; ++j) {
                const auto p = mesh->Node(nodes[j]).Transformed(location);
                triangle[j] = {p.X(), p.Y(), p.Z()};
            }
            result.push_back(triangle);
        }
    }
}
