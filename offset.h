#ifndef OFFSET_H
#define OFFSET_H

#include "storage.h"
#include "edge_detect.h"

namespace voxel_offset {
// Packed one-voxel 26-neighbour dilation minus the input. Requires an owning
// bit grid with a chunk size divisible by eight; other cases use the scalar path.
VOXEL_API void packed(const chunked_voxel_storage&, chunked_voxel_storage&,
                     const std::function<void(float)>&);
}

template <size_t N=1U, size_t D=3U>
class offset : public post_process {
private:
	chunked_voxel_storage * storage_;
	chunked_voxel_storage * output_;
	std::array<vec_n<3, size_t>, 2> extents_;
	bool same_dim_;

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

		bool enough_padding = true;

		chunked_voxel_storage* base = storage;
		if (storage_->base()) {
			base = storage_->base();
		}

		if (false && ((base->bounds()[0] < N).any() || ((base->extents() - base->bounds()[1]) < (N + 1U)).any())) {

			// @todo output might be truncated.

			same_dim_ = false;

			double ox, oy, oz, d = storage->voxel_size();
			size_t dimx, dimy, dimz, chunk_size = 128;

			storage_->origin().tie(ox, oy, oz);
			storage_->extents().tie(dimx, dimy, dimz);

			if (storage_->base()) {
				chunked_voxel_storage* base = storage_->base();
				base->origin().tie(ox, oy, oz);
				base->extents().tie(dimx, dimy, dimz);
			}

			// Grow voxel volume
			ox -= d * N;
			oy -= d * N;
			oz -= d * N;
			dimx += 2 * N;
			dimy += 2 * N;
			dimz += 2 * N;

			if (storage_->base()) {
				chunk_size = storage_->chunk_size();
			}

			output_ = new chunked_voxel_storage(
				ox, oy, oz, d, dimx, dimy, dimz, chunk_size
				);

		} else {

			same_dim_ = true;

			output_ = storage_->empty_copy();

		}

		extents_ = storage->original_bounds();
	}

public:
	static const bool UNION_INPUT = false;

	chunked_voxel_storage * operator()(chunked_voxel_storage* storage) {
		init_(storage);
		if constexpr (N == 1 && D == 3) {
			if (storage->has_value_type(bit_t{}) && !storage->base() && storage->chunk_size()%8 == 0) {
				voxel_offset::packed(*storage,*output_,[this](float f) { progress(f); });
				return output_;
			}
		}

		size_t i0, i1, j0, j1, k0, k1;
		storage->bounds()[0].tie(i0, j0, k0);
		storage->bounds()[1].tie(i1, j1, k1);

		auto extents = output_->extents().as<long>();
		auto zero = make_vec<long>(0, 0, 0);

		const long cs=storage->chunk_size();
		const size_t chunks=(i1/cs-i0/cs+1)*(j1/cs-j0/cs+1)*(k1/cs-k0/cs+1);
		voxel_progress::reporter chunk_progress("chunks",chunks);
		size_t completed=0;
		vec_n<3, size_t> ijk;
		for(long cx=i0/cs;cx<=long(i1)/cs;++cx)
		for(long cy=j0/cs;cy<=long(j1)/cs;++cy)
		for(long cz=k0/cs;cz<=long(k1)/cs;++cz) {
		for (long i = std::max(long(i0),cx*cs); i <= std::min(long(i1),(cx+1)*cs-1); ++i) {

			ijk.get(0) = i;
			for (long j = std::max(long(j0),cy*cs); j <= std::min(long(j1),(cy+1)*cs-1); ++j) {
				ijk.get(1) = j;
				bool inside = false;
				for (long k = std::max(long(k0),cz*cs); k <= std::min(long(k1),(cz+1)*cs-1); ++k) {
					ijk.get(2) = k;

					const vec_n<3, long> ijk = vec_n<3, long>(i, j, k);

					if (!get_(ijk.as<size_t>())) {
						continue;
					}

					for (long di = -1; di <= 1; ++di) {
						for (long dj = -1; dj <= 1; ++dj) {
							for (long dk = (D == 3 ? -1 : 0); dk <= (D == 3 ? 1 : 0); ++dk) {
								const vec_n<3, long> ijk2 = ijk + vec_n<3, long>(di, dj, dk);
								if ((ijk2 >= zero).all() && (ijk2 < extents).all()) {
									if (!get_(ijk2.as<size_t>())) {
										if (same_dim_) {
											output_->Set(ijk2.as<size_t>());
										} else {
											output_->Set(ijk2.as<size_t>() + vec_n<3, size_t>(N, N, N));
										}
									}
								}
							}
						}
					}
				}
			}
		}

		chunk_progress.update(++completed);
		progress(static_cast<float>(completed)/chunks);
		}
		chunk_progress.finish();
		progress(1.);

		return output_;
	}
};

#endif
