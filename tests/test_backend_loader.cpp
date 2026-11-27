#include "../triangle_voxelizer.h"
#include <gtest/gtest.h>
#include <cstdlib>
#include <string>
namespace {
void set_path(const char* path) {
#ifdef _WIN32
    _putenv_s("VOXEL_BACKEND_PATH",path ? path : "");
#else
    if (path) setenv("VOXEL_BACKEND_PATH",path,1); else unsetenv("VOXEL_BACKEND_PATH");
#endif
}
class BackendLoader : public ::testing::Test {
    bool had_path = false;
    std::string old_path;
    void SetUp() override {
        if (auto path = std::getenv("VOXEL_BACKEND_PATH")) { had_path=true; old_path=path; }
    }
    void TearDown() override { set_path(had_path ? old_path.c_str() : nullptr); }
};
TEST_F(BackendLoader, CpuDoesNotNeedPluginAndCudaFailsExplicitly) {
    set_path(VOXEL_BAD_PLUGIN_DIR "/does-not-exist");
    EXPECT_NO_THROW(triangle_voxelizer cpu);
    EXPECT_FALSE(triangle_voxelizer_available(voxelizer_backend::cuda));
    EXPECT_THROW(triangle_voxelizer cuda(select_voxelizer("two_pass","cuda")),std::exception);
}
TEST_F(BackendLoader, RejectsIncompatibleAbiBeforeCreatingContext) {
    set_path(VOXEL_BAD_PLUGIN_DIR);
    EXPECT_FALSE(triangle_voxelizer_available(voxelizer_backend::cuda));
    try { triangle_voxelizer cuda(select_voxelizer("two_pass","cuda")); FAIL(); }
    catch (const std::runtime_error& e) { EXPECT_NE(std::string(e.what()).find("Incompatible"),std::string::npos); }
}
TEST_F(BackendLoader, ReportsPluginErrorsWithoutCrossingExceptionBoundary) {
    set_path(VOXEL_FAILURE_PLUGIN_DIR);
    EXPECT_TRUE(triangle_voxelizer_available(voxelizer_backend::cuda));
    try { triangle_voxelizer cuda(select_voxelizer("two_pass","cuda")); FAIL(); }
    catch (const std::runtime_error& e) { EXPECT_NE(std::string(e.what()).find("fixture: device creation failed"),std::string::npos); }
    EXPECT_NO_THROW(triangle_voxelizer cpu);
}
}
