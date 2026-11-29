#include "../voxelizer.h"
#include "../writer.h"
#include "../processor.h"


#include <BRep_Builder.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>

#include <gtest/gtest.h>


#ifdef WIN32
#define DIRSEP "\\"
#else
#define DIRSEP "/"
#endif

TEST(Voxelization, DISABLED_IfcCovering) {}
