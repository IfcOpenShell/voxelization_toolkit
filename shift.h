#ifndef SHIFT_H
#define SHIFT_H

#include "storage.h"

class shift {
public:
	chunked_voxel_storage* until = nullptr;
	boost::optional<int> max_depth;

	chunked_voxel_storage* operator()(chunked_voxel_storage* storage, int dx, int dy, int dz) {
		chunked_voxel_storage* shifted = storage->empty_copy();
		auto bounds = storage->bounds();

		auto extents = shifted->extents().as<long>();
		auto zero = make_vec<long>(0, 0, 0);

		auto dxyz = make_vec<long>(dx, dy, dz);

        voxel_value_buffer value;
        BEGIN_LOOP_I2(bounds[0], bounds[1])
            if(storage->Get(ijk)) {
                const auto destination=ijk.as<long>()+dxyz;
                if((destination>=zero).all() && (destination<extents).all()) {
                    storage->Get(ijk,value);
                    shifted->Set(destination.as<size_t>(),value);
                }
            }
        END_LOOP;

		return shifted;
	}
};

#endif
