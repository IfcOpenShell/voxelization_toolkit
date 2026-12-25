#include "../storage.h"
#include "../triangle_voxelizer.h"
#include <gtest/gtest.h>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <thread>

namespace fs = std::filesystem;
namespace {
struct temporary_directory {
    fs::path path = fs::temp_directory_path() / ("voxel-arena-test-" + std::to_string(std::chrono::high_resolution_clock::now().time_since_epoch().count()));
    std::string previous = get_storage_dir();
    temporary_directory() { fs::create_directory(path); }
    ~temporary_directory() { set_storage_dir(previous); std::error_code e; fs::remove_all(path,e); }
    size_t files() const { return size_t(std::distance(fs::directory_iterator(path), fs::directory_iterator{})); }
};
}
TEST(MappedArena, GrowthReuseAlignmentAndCleanup) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(), 4096);
    {
        auto arena = current_storage_arena();
        EXPECT_TRUE(arena->mapped());
        void* first = arena->allocate(4096,16);
        std::memset(first,42,4096);
        void* second = arena->allocate(4096,16);
        EXPECT_NE(first,second);
        EXPECT_EQ(reinterpret_cast<uintptr_t>(second)%16,0);
        EXPECT_EQ(static_cast<unsigned char*>(first)[4095],42);
#ifdef _WIN32
        EXPECT_EQ(dir.files(),2);
#else
        EXPECT_EQ(dir.files(),0); // POSIX mappings have already been unlinked.
#endif
        arena->deallocate(first,4096,16);
        EXPECT_EQ(arena->allocate(4096,16),first);
        arena->deallocate(first,4096,16);
        arena->deallocate(second,4096,16);
        EXPECT_THROW(arena->allocate(SIZE_MAX,16),std::bad_alloc);
        EXPECT_THROW(arena->allocate(128,32),std::invalid_argument);
        EXPECT_THROW(arena->allocate(128,3),std::invalid_argument);
    }
    EXPECT_EQ(dir.files(),0);
}
TEST(MappedArena, SplitCoalesceAndZeroReusedPayloads) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(),4096);
    auto arena = current_storage_arena();
    auto* first = arena->allocate(1024,16);
    auto* second = arena->allocate(1024,16);
    arena->deallocate(first,1024,16);
    arena->deallocate(second,1024,16);
    EXPECT_EQ(arena->allocate(2048,16),first);
    arena->deallocate(first,2048,16);
    EXPECT_EQ(arena->allocate(1024,16),first);
    arena->deallocate(first,1024,16);
    {
        continuous_voxel_storage<voxel_uint32_t> chunk(0,0,0,1,4,4,4);
        chunk.Set(make_vec<size_t>(1,1,1),0x12345678);
        EXPECT_TRUE(chunk.is_mapped());
        chunk.unmap();
        EXPECT_FALSE(chunk.is_mapped());
        uint32_t value = 0;
        chunk.Get(make_vec<size_t>(1,1,1),&value);
        EXPECT_EQ(value,0x12345678);
    }
    continuous_voxel_storage<voxel_uint32_t> fresh(0,0,0,1,4,4,4);
    EXPECT_EQ(fresh.count(),0);
    for(size_t i=0;i<64;++i) EXPECT_EQ(fresh.data()[i],0);
}
TEST(MappedArena, SettingChangesKeepLiveAllocationsAndViewsValid) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(),4096);
    {
        chunked_voxel_storage source(0,0,0,1,16,16,16,4);
        source.Set(make_vec<size_t>(1,1,1));
        auto view = std::unique_ptr<chunked_voxel_storage>(chunked_voxel_storage::make(&source,0,1));
        set_storage_dir("");
        EXPECT_FALSE(current_storage_arena()->mapped());
        EXPECT_TRUE(view->Get(make_vec<size_t>(1,1,1)));
        auto copy = std::unique_ptr<chunked_voxel_storage>(source.copy());
        copy->Set(make_vec<size_t>(2,2,2));
        EXPECT_FALSE(source.Get(make_vec<size_t>(2,2,2)));
#ifdef _WIN32
        EXPECT_GT(dir.files(),0);
#endif
    }
    EXPECT_EQ(dir.files(),0);
}
TEST(MappedArena, FailureLeavesSettingsAndDataIntact) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(),4096);
    arena_vector<int> values(5000,123);
    EXPECT_THROW(set_storage_dir((dir.path/"missing").string()),std::invalid_argument);
    EXPECT_EQ(get_storage_dir(),fs::absolute(dir.path).string());
    EXPECT_THROW(set_storage_dir("",0),std::invalid_argument);
    // Deterministic file creation failure after successful configuration.
    const auto unavailable = dir.path/"unavailable";
    fs::create_directory(unavailable);
    storage_arena failed(unavailable.string(),4096);
    fs::remove(unavailable);
    EXPECT_THROW(failed.allocate(100000,16),std::runtime_error);
    EXPECT_EQ(values.front(),123);
    EXPECT_EQ(values.back(),123);
    values.resize(30000,321);
    EXPECT_EQ(values[4999],123);
    EXPECT_EQ(values.back(),321);
}
TEST(MappedArena, ConcurrentAllocationsHaveDistinctOwnership) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(),4096);
    auto arena = current_storage_arena();
    std::vector<std::thread> threads;
    std::array<arena_vector<int>,4> values;
    for(size_t i=0;i<values.size();++i) threads.emplace_back([&,i]{ values[i].resize(10000,int(i+1)); });
    for(auto& t:threads) t.join();
    for(size_t i=0;i<values.size();++i) for(auto value:values[i]) ASSERT_EQ(value,i+1);
}
TEST(MappedArena, ProcessExitReclaimsFilesWithoutCppDestructors) {
    // Windows death tests re-execute the test. Carry the parent's directory
    // through the environment so both processes inspect the same files.
    const char* inherited=std::getenv("VOXEL_ARENA_EXIT_TEST_DIR");
    std::unique_ptr<temporary_directory> dir;
    if (!inherited) dir=std::make_unique<temporary_directory>();
    const std::string directory=inherited ? inherited : dir->path.string();
    if (dir) {
#ifdef _WIN32
        _putenv_s("VOXEL_ARENA_EXIT_TEST_DIR",directory.c_str());
#else
        setenv("VOXEL_ARENA_EXIT_TEST_DIR",directory.c_str(),1);
#endif
    }
    EXPECT_EXIT({
        set_storage_dir(directory,4096);
        auto* leaked = new chunked_voxel_storage(0,0,0,1,16,16,16,4);
        leaked->Set(make_vec<size_t>(1,1,1));
        std::_Exit(0);
    },::testing::ExitedWithCode(0),"");
    if (dir) {
#ifdef _WIN32
        _putenv_s("VOXEL_ARENA_EXIT_TEST_DIR","");
#else
        unsetenv("VOXEL_ARENA_EXIT_TEST_DIR");
#endif
        EXPECT_EQ(dir->files(),0);
    }
}
TEST(MappedArena, AllFormatsAndBothExecutors) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(),4096);
    const std::vector<std::array<std::array<double, 3>, 3>> triangles{{{{1.2, 1.3, 1.4}, {14.2, 1.3, 1.4}, {1.2, 14.3, 10.4}}}};
    for(auto format: {voxel_desc_t(bit_t{}),voxel_desc_t(voxel_uint8_t{}),voxel_desc_t(voxel_uint32_t{}),voxel_desc_t(normal_and_curvature_t{}),voxel_desc_t(voxel_float32_t{}),voxel_desc_t(eigenvalues_t{})}) {
        chunked_voxel_storage single(0,0,0,1,16,16,16,4,format), two(0,0,0,1,16,16,16,4,format);
        rasterize_single_pass(triangles,single);
        voxelizer_options options; options.execution_mode=voxelizer_execution_mode::two_pass;
        triangle_voxelizer executor(options); executor.Convert(triangles,two);
        ASSERT_GT(single.count(),0);
        EXPECT_EQ(single.count(),two.count());
        for(size_t x=0;x<16;++x) for(size_t y=0;y<16;++y) for(size_t z=0;z<16;++z)
            EXPECT_EQ(single.Get(make_vec(x,y,z)),two.Get(make_vec(x,y,z)));
    }
}
// Run explicitly inside a Linux container with a 128 MiB memory limit and no
// swap. A real 256 MiB uint32 grid must survive a full write/read pass.
TEST(MappedArena, DISABLED_LargerThanRam) {
    temporary_directory dir;
    set_storage_dir(dir.path.string(),4*1024*1024);
    {
        chunked_voxel_storage grid(0,0,0,1,256,512,512,64,voxel_uint32_t{});
        for(size_t x=0;x<4;++x) for(size_t y=0;y<8;++y) for(size_t z=0;z<8;++z) {
            auto* chunk=static_cast<continuous_voxel_storage<voxel_uint32_t>*>(grid.get_or_create_chunk(make_vec(x,y,z)));
            const uint32_t value=uint32_t(1+x+4*(y+8*z));
            for(size_t i=0;i<64;++i) for(size_t j=0;j<64;++j) for(size_t k=0;k<64;++k)
                chunk->Set(make_vec(i,j,k),value);
        }
        EXPECT_EQ(grid.count(),size_t(256)*512*512);
        for(size_t x=0;x<4;++x) for(size_t y=0;y<8;++y) for(size_t z=0;z<8;++z) {
            auto* chunk=static_cast<continuous_voxel_storage<voxel_uint32_t>*>(grid.get_chunk(make_vec(x,y,z)));
            const uint32_t value=uint32_t(1+x+4*(y+8*z));
            for(size_t i=0;i<64*64*64;++i) ASSERT_EQ(chunk->data()[i],value);
        }
    }
    EXPECT_EQ(dir.files(),0);
}
