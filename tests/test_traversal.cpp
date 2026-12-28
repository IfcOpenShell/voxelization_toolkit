#include "../traversal.h"
#include "../storage.h"

#include <iostream>

#include <gtest/gtest.h>

TEST(Traversal, Outmost) {
	auto storage = new chunked_voxel_storage(0., 0., 0., 0.1, 10, 10, 10, 10);

	for (size_t i = 2; i < 7; ++i) {
		for (size_t j = 2; j < 7; ++j) {
			for (size_t k = 2; k < 7; ++k) {
				if (((make_vec(4, 4, 4) - make_vec(i, j, k).as<int>()).abs() < 2).all()) {
					continue;
				}
				storage->Set(make_vec(i, j, k ));
			}
		}
	}

	ASSERT_EQ(storage->count(), 5 * 5 * 2 + 5 * 3 * 2 + 3 * 3 * 2);
	
	storage->Set(make_vec<size_t>(4, 4, 4));

	ASSERT_EQ(storage->count(), 5 * 5 * 2 + 5 * 3 * 2 + 3 * 3 * 2 + 1);

	auto leftmost = query_leftmost()(storage);
	ASSERT_EQ(leftmost.get(0), 2);

	int count = 0;
	visitor<>()([&count](const tagged_index&) {
		count++;
	}, storage, leftmost);

	auto outmost = keep_outmost()(storage);
	ASSERT_EQ(outmost->count(), 5 * 5 * 2 + 5 * 3 * 2 + 3 * 3 * 2);
}

TEST(Traversal, MaxDepth) {
	auto storage = new chunked_voxel_storage(0., 0., 0., 0.1, 10, 10, 10, 10);

	for (int i = 2; i < 7; ++i) {
		for (int j = 2; j < 7; ++j) {
			for (int k = 2; k < 7; ++k) {
				if (((make_vec(4, 4, 4) - make_vec(i, j, k)).abs() < 2).all()) {
					continue;
				}
				storage->Set(make_vec(i, j, k).as<size_t>());
			}
		}
	}

	ASSERT_EQ(storage->count(), 5 * 5 * 2 + 5 * 3 * 2 + 3 * 3 * 2);

	storage->Set(make_vec<size_t>(4, 4, 4));

	ASSERT_EQ(storage->count(), 5 * 5 * 2 + 5 * 3 * 2 + 3 * 3 * 2 + 1);

	auto leftmost = query_leftmost()(storage);
	ASSERT_EQ(leftmost.get(0), 2);

	int count = 0;
	visitor<>()([&count](const tagged_index&) {
		count++;
	}, storage, leftmost);

	auto outmost = keep_outmost()(storage);
	ASSERT_EQ(outmost->count(), count);
	ASSERT_EQ(outmost->count(), 5 * 5 * 2 + 5 * 3 * 2 + 3 * 3 * 2);
	
	// The expected depth includes the original seed.
	static const int expected_count_for_depths[] = { 1, 4, 10 };

	for (int i = 0; i < 3; ++i) {
		visitor<> v;
		v.max_depth = i;
		count = 0;
		v([&count](const tagged_index& v) {
			count++;
		}, storage, make_vec<size_t>(2, 2, 2));

		ASSERT_EQ(count, expected_count_for_depths[i]);
	}
}

namespace {
size_t count_test_components(chunked_voxel_storage* grid, const component_search& search = {}) {
    size_t count=0;
    connected_components(grid,[&](chunked_voxel_storage*) {++count;},search);
    return count;
}
}

TEST(Components, WindowMetricsAndTransitiveGaps) {
    chunked_voxel_storage grid(-10,2,3,.1,16,16,16,4);
    grid.Set(make_vec<size_t>(0,0,0));
    grid.Set(make_vec<size_t>(2,0,0));
    grid.Set(make_vec<size_t>(4,0,0));
    EXPECT_EQ(count_test_components(&grid),3);
    component_search search;
    search.manhattan_distance=2;
    EXPECT_EQ(count_test_components(&grid,search),1);
    std::unique_ptr<chunked_voxel_storage> labels(label_components(&grid,search));
    EXPECT_TRUE(labels->has_value_type(voxel_uint32_t{}));
    EXPECT_EQ(labels->count(),3);
    for (const auto p:grid) {uint32_t v=0;labels->Get(p,&v);EXPECT_EQ(v,1);}
    EXPECT_EQ(grid.count(),3);
    EXPECT_FALSE(labels->Get(make_vec<size_t>(1,0,0)));
    search.manhattan_distance=0;
    EXPECT_EQ(count_test_components(&grid,search),3);
    search.manhattan_distance=boost::none;
    search.cube_size=5;
    EXPECT_EQ(count_test_components(&grid,search),1);
}

TEST(Components, CubeManhattanAndEuclideanDiffer) {
    chunked_voxel_storage grid(0,0,0,1,16,16,16,4);
    grid.Set(make_vec<size_t>(3,3,3));
    grid.Set(make_vec<size_t>(4,4,4));
    component_search search;
    EXPECT_EQ(count_test_components(&grid),2);
    search.cube_size=3;
    EXPECT_EQ(count_test_components(&grid,search),1);
    search.cube_size=boost::none;search.manhattan_distance=2;
    EXPECT_EQ(count_test_components(&grid,search),2);
    search.manhattan_distance=3;
    EXPECT_EQ(count_test_components(&grid,search),1);
    search.manhattan_distance=boost::none;search.euclidean_distance=1.732;
    EXPECT_EQ(count_test_components(&grid,search),2);
    search.euclidean_distance=std::sqrt(3.);
    EXPECT_EQ(count_test_components(&grid,search),1);
}

TEST(Components, EmptyInvalidAndLargeRanges) {
    chunked_voxel_storage grid(0,0,0,1,8,8,8,4);
    std::unique_ptr<chunked_voxel_storage> labels(label_components(&grid));
    EXPECT_EQ(labels->count(),0);
    component_search search;
    search.cube_size=2;EXPECT_THROW(label_components(&grid,search),std::invalid_argument);
    search.cube_size=-1;EXPECT_THROW(count_test_components(&grid,search),std::invalid_argument);
    search.cube_size=3;search.manhattan_distance=1;
    EXPECT_THROW(count_test_components(&grid,search),std::invalid_argument);
    search.cube_size=boost::none;search.manhattan_distance=-1;
    EXPECT_THROW(count_test_components(&grid,search),std::invalid_argument);
    search.manhattan_distance=boost::none;
    for(double d:{-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
        search.euclidean_distance=d;EXPECT_THROW(count_test_components(&grid,search),std::invalid_argument);
    }
    grid.Set(make_vec<size_t>(0,0,0));grid.Set(make_vec<size_t>(7,7,7));
    search.euclidean_distance=1e100;
    EXPECT_EQ(count_test_components(&grid,search),1);
}

TEST(Components, PreserveWideValuesAndLabelByOccupancy) {
    chunked_voxel_storage grid(0,0,0,1,8,8,8,4,normal_and_curvature_t{});
    normal_and_curvature<int16_t> value(123,456,789,42);
    const auto a=make_vec<size_t>(3,3,3),b=make_vec<size_t>(4,3,3),c=make_vec<size_t>(7,7,7);
    grid.Set(a,&value);grid.Set(b,&value);grid.Set(c,&value);
    size_t total=0;
    connected_components(&grid,[&](chunked_voxel_storage* component) {
        for(const auto p:*component) {
            normal_and_curvature<int16_t> actual;component->Get(p,&actual);
            EXPECT_EQ(actual.nxyz_curv,value.nxyz_curv);++total;
        }
    });
    EXPECT_EQ(total,3);
    std::unique_ptr<chunked_voxel_storage> labels(label_components(&grid));
    uint32_t av=0,bv=0,cv=0;labels->Get(a,&av);labels->Get(b,&bv);labels->Get(c,&cv);
    EXPECT_EQ(av,bv);EXPECT_NE(av,cv);EXPECT_GT(av,0);EXPECT_GT(cv,0);
}
