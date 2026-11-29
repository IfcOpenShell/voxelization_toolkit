#include "../voxelizer.h"
#include "../writer.h"
#include "../processor.h"

#ifdef WITH_IFC
#include <ifcparse/file.h>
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

TEST(Voxelization, DISABLED_IfcWall) {}
