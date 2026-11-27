#ifndef FILL_GAPS_H
#define FILL_GAPS_H

#include "storage.h"
#include "edge_detect.h"

class fill_gaps : public post_process {
private:
	chunked_voxel_storage * storage_;
	chunked_voxel_storage * output_;
	std::array<vec_n<3, size_t>, 2> extents_;


	bool get_(const vec_n<3, size_t>& pos) {
		if ((pos < extents_[0]).any()) {
			return false;
		}

		if ((pos > extents_[1]).any()) {
			return false;
		}

		return storage_->Get(pos);
	}


	void init_(chunked_voxel_storage* storage) {
		storage_ = storage;
		output_ = storage_->empty_copy();
		extents_ = storage->original_bounds();
		
	}

public:
	static const bool UNION_INPUT = true;

	chunked_voxel_storage* operator()(chunked_voxel_storage* storage) {
		init_(storage);

		size_t i0, i1, j0, j1, k0, k1;
		storage->bounds()[0].tie(i0, j0, k0);
		storage->bounds()[1].tie(i1, j1, k1);

		std::vector<vec_n<3, long>> opposites{ 
			make_vec<long>(1,0,0),
			make_vec<long>(0,1,0),
			make_vec<long>(0,0,1)
		};

		vec_n<3, size_t> ijk;
		for (long i = i0; i <= (long)i1; ++i) {
			progress(static_cast<float>(i - i0) / (i1 - i0));

			ijk.get(0) = i;
			for (long j = j0; j <= (long)j1; ++j) {
				ijk.get(1) = j;
				bool inside = false;
				for (long k = k0; k <= (long)k1; ++k) {
					ijk.get(2) = k;

					const vec_n<3, long> ijk = vec_n<3, long>(i, j, k);

					if (get_(ijk.as<size_t>())) {
						continue;
					}

					bool opposing_set = false;

					for (const auto& opp : opposites) {
						if (get_((ijk + opp).as<size_t>()) &&
							get_((ijk - opp).as<size_t>()))
						{
							opposing_set = true;
							break;
						}
					}

					if (opposing_set) {
						output_->Set(ijk.as<size_t>());
					}
				}
			}
		}

		progress(1.);

		return output_;
	}
};

#endif