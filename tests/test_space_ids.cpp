#include "../voxelizer.h"
#include "../writer.h"
#include "../processor.h"
#ifdef IFCOPENSHELL_08
#include "../voxec.h"
#endif

#ifdef WITH_IFC
#include <ifcparse/IfcFile.h>
#ifdef IFCOPENSHELL_05
#include <ifcgeom/IfcGeomIterator.h>
using namespace Ifc2x3;
#elif !defined(IFCOPENSHELL_08)
#include <ifcgeom_schema_agnostic/IfcGeomIterator.h>
#endif
#endif

#include <BRep_Builder.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>

#include <gtest/gtest.h>

#ifdef WIN32
#define DIRSEP "\\"
#else
#define DIRSEP "/"
#endif

#if defined(WITH_IFC) && !defined(IFCOPENSHELL_05)
TEST(Voxelization, IfcSpaceIds) {
#ifdef IFCOPENSHELL_08
    Logger::Root().SetOutput(&std::cerr, &std::cerr);
    json_logger::register_output(json_logger::FMT_TEXT, &std::cerr);
#endif
	const std::string input_filename = ".." DIRSEP "tests" DIRSEP "fixtures" DIRSEP "duplex.ifc";

	IfcParse::IfcFile ifc_file(input_filename);

	const double d = 0.5;

	ASSERT_TRUE(ifc_file.good());

#ifdef IFCOPENSHELL_08
	filtered_files_t files;
	files.files.push_back(&ifc_file);
	scope_map arguments;
	arguments["input"] = files;
	arguments["include"] = function_arg_value_type(std::vector<std::string>{"IfcSpace"});
	std::unique_ptr<geometry_collection_t> geometry(
		boost::get<geometry_collection_t*>(op_create_geometry<chunked_voxel_storage>{}.invoke(arguments)));
	geometry_collection_t& geoms = *geometry;
#else
	IfcGeom::IteratorSettings settings_surface;
	settings_surface.set(IfcGeom::IteratorSettings::DISABLE_TRIANGULATION, true);
	settings_surface.set(IfcGeom::IteratorSettings::USE_WORLD_COORDS, true);

	IfcGeom::entity_filter ef;
	ef.include = true;
	ef.entity_names = { "IfcSpace" };
	ef.traverse = false;

	auto filters = std::vector<IfcGeom::filter_t>({ ef });

	IfcGeom::Iterator it(settings_surface, &ifc_file, filters, 1);

	ASSERT_TRUE(it.initialize());

	geometry_collection_t geoms;

	while (true) {
		TopoDS_Compound C = it.get_native()->geometry().as_compound();
		BRepMesh_IncrementalMesh(C, 0.001);
		geoms.push_back({ {&ifc_file, it.get_native()->id()}, C });
		if (!it.next()) {
			break;
		}
	}
#endif
	
	Bnd_Box global_bounds;
	for (auto& P : geoms) {
		BRepBndLib::Add(P.second, global_bounds);
	}

	double x1, y1, z1, x2, y2, z2;
	global_bounds.Get(x1, y1, z1, x2, y2, z2);
	int nx = (int)ceil((x2 - x1) / d) + 10;
	int ny = (int)ceil((y2 - y1) / d) + 10;
	int nz = (int)ceil((z2 - z1) / d) + 10;

	x1 -= d * 5;
	y1 -= d * 5;
	z1 -= d * 5;

	chunked_voxel_storage* storage = new chunked_voxel_storage(x1, y1, z1, d, nx, ny, nz, 64, voxel_uint32_t{});

	{
		progress_writer progress_1("test_space_ids");
		processor pr(storage, progress_1);
		pr.use_scanline() = false;
		pr.process(geoms.begin(), geoms.end(), VOLUME_PRODUCT_ID(), output(MERGED(), "test_space_ids.vox"));
	}

	// PRINT WORLD BOUNDS OF STORAGE...e b

	std::ofstream fs("boundaries.obj");
	obj_export_helper oeh{ fs };
	storage->obj_export(oeh, false, true);
}
#else
TEST(Voxelization, DISABLED_IfcSpaceIds) {}
#endif
