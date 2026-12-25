#ifndef VOXEL_STORAGE_H
#define VOXEL_STORAGE_H
#include "operation_progress.h"

#include "voxel_chunk.h"

class chunked_voxel_storage;

class set_voxel_iterator {
	chunked_voxel_storage* storage_;
	vec_n<3, size_t> current_;
	std::array<vec_n<3, size_t>, 2> bounds_;
public:
	set_voxel_iterator(chunked_voxel_storage* storage, vec_n<3, size_t> current);
	set_voxel_iterator& operator++();
	bool neighbour(const vec_n<3, long>& d) const;
	void* value(void*) const;
	void* neighbour_value(const vec_n<3, long>& d, void*) const;
    void* value(voxel_value_buffer&) const;
    void* neighbour_value(const vec_n<3,long>& d,voxel_value_buffer&) const;

	bool operator==(set_voxel_iterator other) const { return (current_ == other.current_).all(); }
	bool operator!=(set_voxel_iterator other) const { return (current_ != other.current_).any(); }
	const vec_n<3, size_t>& operator*() const { return current_; }
};

struct obj_export_helper {
	std::ostream* stream;
	size_t vert_counter;
	bool normals_emitted = false;
	
	obj_export_helper(std::ostream& fs, size_t n = 1)
		: stream(&fs), vert_counter(n) {}
};

class voxel_grid {
protected:
	double ox_, oy_, oz_, lx_, ly_, lz_;
	double d_;
	size_t dimx_, dimy_, dimz_;

	vec_n<3, double> origin_;

public:
	voxel_grid(double ox, double oy, double oz, double d, size_t dimx, size_t dimy, size_t dimz)
		: ox_(ox)
		, oy_(oy)
		, oz_(oz)
		, lx_(dimx * d)
		, ly_(dimy * d)
		, lz_(dimz * d)
		, d_(d)
		, dimx_(dimx)
		, dimy_(dimy)
		, dimz_(dimz)
		, origin_(ox_, oy_, oz_)
	{}

	bool GetVoxelX(double& x, size_t& i) const {
		i = (size_t)std::floor((x - ox_) / d_);
		return true;
	}

	bool GetVoxelY(double& y, size_t& j) const {
		j = (size_t)std::floor((y - oy_) / d_);
		return true;
	}

	bool GetVoxelZ(double& z, size_t& k) const {
		k = (size_t)std::floor((z - oz_) / d_);
		return true;
	}

	bool GetCenter(size_t i, size_t j, size_t k, double& x, double& y, double& z) {
		x = ox_ + i * d_ + d_ / 2.;
		y = oy_ + j * d_ + d_ / 2.;
		z = oz_ + k * d_ + d_ / 2.;
		return true;
	}

	size_t GetNbX() const { return dimx_; }
	size_t GetNbY() const { return dimy_; }
	size_t GetNbZ() const { return dimz_; }

	double voxel_size() const { return d_; }

	const vec_n<3, double>& origin() const { return origin_; }

};

// One concrete top-level grid. Value formats only select the internal chunks.
class chunked_voxel_storage final : public voxel_grid {
private:
    mutable std::array<vec_n<3, size_t>, 2> bounds_;
    voxel_desc_t format_;
    voxel_chunk** chunks_ = nullptr;
    arena_vector<voxel_chunk*> owned_chunks_;
    chunked_voxel_storage* base_ = nullptr;
    void initialize_chunks() {
        if (!chunk_size_ || d_ <= 0) throw std::invalid_argument("Invalid voxel or chunk size");
        if (!has_value_type(bit_t{}) && !has_value_type(voxel_uint8_t{}) &&
            !has_value_type(voxel_uint32_t{}) && !has_value_type(normal_and_curvature_t{}) &&
            !has_value_type(voxel_float32_t{}) && !has_value_type(eigenvalues_t{}))
            throw std::invalid_argument("Unsupported voxel format");
        if (total_nchunks_ > owned_chunks_.max_size()) throw std::length_error("Chunk directory too large");
        owned_chunks_.resize(total_nchunks_, nullptr);
        chunks_ = owned_chunks_.data();
    }
    void release(voxel_chunk*) {}
	// hack for multithreading
	bool bounds_locked_;

	size_t chunk_size_, nchunksx_, nchunksy_, nchunksz_, total_nchunks_;
	vec_n<3, long> grid_offset_;

	inline void validate_chunk_index(const vec_n<3, size_t>& c) const {
#ifndef NDEBUG
		if ((c >= vec_n<3, size_t>(nchunksx_, nchunksy_, nchunksz_)).any()) {
			throw std::runtime_error("Chunk index out of range");
		}
#endif
	}

	/////
	// Some helper stuff for boolean operations

	chunked_voxel_storage* new_with_size(vec_n<3, long> idx, vec_n<3, size_t> numchunks) { return new chunked_voxel_storage(idx, d_, chunk_size_, numchunks, format_); }

	enum boolean_mode { OP_UNION, OP_SUBTRACTION, OP_INTERSECTION };
	enum chunk_status { CK_EMPTY, CK_MIXED_IMPL, CK_MIXED_EXPL, CK_FULL };

	void* next_slot() {
		return nullptr;
	}

	static voxel_chunk* get_chunk(const chunked_voxel_storage* this_, const vec_n<3, long>& idx) {
		auto idx_local = idx - this_->grid_offset_;
		return this_->get_chunk(idx_local.as<size_t>());
	}

	static void set_chunk(chunked_voxel_storage* this_, const vec_n<3, long>& idx, voxel_chunk* c) {
		auto idx_local = idx - this_->grid_offset_;
		// @todo free
		this_->set_chunk(idx_local.as<size_t>(), c);
	}

	static chunk_status get_chunk_status_local(const chunked_voxel_storage* this_, const vec_n<3, size_t>& idx) {
		auto c = this_->get_chunk(idx);
		auto cs = this_->chunk_size_;
		if (c == nullptr || c->count() == 0) {
			return CK_EMPTY;
		} else if (c->count() == cs * cs * cs) {
			return CK_FULL;
		} else if (c->is_explicit()) {
			return CK_MIXED_EXPL;
		} else {
			return CK_MIXED_IMPL;
		}
	}

	static chunk_status get_chunk_status(const chunked_voxel_storage* this_, const vec_n<3, long>& idx) {
		auto idx_local = idx - this_->grid_offset_;
		if ((idx_local < make_vec<long>(0, 0, 0)).any() || (idx_local.as<size_t>() >= this_->num_chunks()).any()) {
			return CK_EMPTY;
		}
		return get_chunk_status_local(this_,idx_local.as<size_t>());
	}

	chunked_voxel_storage* make_explicit(void* location = nullptr) const {
		throw std::runtime_error("Not implemented");
	}

public:
	chunked_voxel_storage* inverted(void* location = nullptr) const {
		auto zero = make_vec<size_t>(0U, 0U, 0U);
		chunked_voxel_storage* n = empty_copy();
		const auto nc=num_chunks();
		voxel_progress::reporter progress("chunks",double(nc.get(0))*nc.get(1)*nc.get(2));
		size_t completed=0;
		BEGIN_LOOP2(zero, num_chunks())
			progress.update(completed++);
			chunk_status Sa = get_chunk_status_local(this, ijk);
			voxel_chunk* to_delete = nullptr;
			voxel_chunk* inv;
			switch (Sa) {
			case CK_FULL:
				// Inversion of full chunk is empty so can remain unset
				break;
			case CK_EMPTY:
				n->create_constant(ijk, 1);
				break;
			case CK_MIXED_IMPL:
				to_delete = get_chunk(ijk)->make_explicit();
			case CK_MIXED_EXPL:
				inv = (to_delete ? to_delete : get_chunk(ijk))->inverted(n->next_slot());
				n->set_chunk(ijk, inv);
			}
			delete to_delete;
		END_LOOP

		progress.finish();
		return n;
	}

private:
	chunked_voxel_storage* boolean_operation(const chunked_voxel_storage* other, boolean_mode mode, bool inplace=false) {
		chunked_voxel_storage* n;

		auto left = grid_offset_;
		auto right = left + num_chunks().as<long>();

		if (chunk_size_ != other->chunk_size_ || std::fabs(voxel_size() - other->voxel_size()) > 1.e-7) {
			throw std::runtime_error("Cowardly refusing to perform different boolean operation on differently spaced grids");
		}

		if (inplace) {
			if ((grid_offset_ != other->grid_offset_).any() || (num_chunks() != other->num_chunks()).any()) {
				throw std::runtime_error("Dimensions need to match for in-place boolean operations");
			}

			n = this;
		} else {			
			left.inplace_minimum(other->grid_offset_);
			right.inplace_maximum(other->grid_offset_ + other->num_chunks().as<long>());
			n = new_with_size(left, (right - left).as<size_t>());
		}

		const auto nc=right-left;
		voxel_progress::reporter progress("chunks",double(nc.get(0))*nc.get(1)*nc.get(2));
		size_t completed=0;
		BEGIN_LOOP2(left, right)
			progress.update(completed++);
			chunk_status Sa = get_chunk_status(this, ijk);
			chunk_status Sb = get_chunk_status(other, ijk);

			if (Sa == CK_EMPTY && Sb == CK_EMPTY) {
				continue;
			}

			auto a = Sa == CK_EMPTY ? nullptr : get_chunk(this, ijk);
			auto b = Sb == CK_EMPTY ? nullptr : get_chunk(other, ijk);

			// static const char* const css[] =  { "CK_EMPTY", "CK_MIXED_IMPL", "CK_MIXED_EXPL", "CK_FULL" };
			// std::cout << "boolean operatoin of chunk " << ijk.format() << " " << css[Sa] << " " << css[Sb] << std::endl;  

			if (mode == OP_UNION) {
				if (Sb == CK_FULL && get_chunk(n, ijk) == nullptr && b->has_value_type(bit_t{})) {
					n->create_constant((ijk - left).as<size_t>(), 1U);
					continue;
				} else if (Sb == CK_EMPTY) {
					if (!inplace) {
						set_chunk(n, ijk, a->copy(n->next_slot()));
					}
					continue;
				} else if ((Sa == CK_EMPTY || Sb == CK_FULL) && n->has_value_type(b->value_type())) {
					// When copying from b we need to check whether datatypes match
					set_chunk(n, ijk, b->copy(n->next_slot()));
					continue;
				}
			} else if (mode == OP_SUBTRACTION) {
				if (Sa == CK_EMPTY) {
					continue;
				} else if (Sb == CK_FULL) {
					set_chunk(n, ijk, nullptr);
					continue;
				} else if (Sb == CK_EMPTY) {
					if (!inplace) {
						set_chunk(n, ijk, a->copy(n->next_slot()));
					}
					continue;
				}
			} else if (mode == OP_INTERSECTION) {
				if (Sa == CK_EMPTY) {
					continue;
				} else if (Sb == CK_EMPTY) {
					set_chunk(n, ijk, nullptr);
					continue;
				} else if (Sb == CK_FULL) {
					if (!inplace) {
						set_chunk(n, ijk, a->copy(n->next_slot()));
					}
					continue;
				} else if (Sa == CK_FULL && n->has_value_type(b->value_type())) {
					set_chunk(n, ijk, b->copy(n->next_slot()));
					continue;
				}
			}

			// @todo superimpose planar primitives

			if (inplace && get_chunk(this, ijk) != nullptr) {
				release(get_chunk(this, ijk));
			}

			voxel_chunk* a_explicit;
			if (a == nullptr) {
				a_explicit = a = n->get_or_create_chunk((ijk - n->grid_offset_).as<size_t>());
			} else {
				a_explicit = a->is_explicit() ? (inplace ? a : a->copy(n->next_slot())) : a->make_explicit(n->next_slot());
			}
			// b is temporary, so not assigned next_slot
			voxel_chunk* b_temp = b->is_explicit() ? nullptr : b->make_explicit();
			voxel_chunk* b_forced_explicit = b_temp ? b_temp : b;
			if (mode == OP_UNION) {
				a_explicit->boolean_union(b_forced_explicit);
			} else if (mode == OP_SUBTRACTION) {
				a_explicit->boolean_subtraction(b_forced_explicit);
			} else if (mode == OP_INTERSECTION) {
				a_explicit->boolean_intersection(b_forced_explicit);
			}
			delete b_temp;

			if (!inplace || a_explicit != a) {
				set_chunk(n, ijk, a_explicit);
			}			
			
		END_LOOP;

		progress.finish();
		return n;
	}

	/////

public:
	size_t chunk_size() const { return chunk_size_; }

	vec_n<3> num_chunks() const { return make_vec(nchunksx_, nchunksy_, nchunksz_); }

	vec_n<3, long> grid_offset() const {
		return grid_offset_;
	}

	chunked_voxel_storage(const vec_n<3, long>& grid_offset, double d, size_t chunk_size, const vec_n<3, size_t>& num_chunks, voxel_desc_t format = bit_t())
		: voxel_grid(
			grid_offset.get<0>() * (long) chunk_size * d,
			grid_offset.get<1>() * (long) chunk_size * d,
			grid_offset.get<2>() * (long) chunk_size * d,
			d,
			num_chunks.get<0>() * chunk_size,
			num_chunks.get<1>() * chunk_size,
			num_chunks.get<2>() * chunk_size)
		, bounds_locked_(false)
		, chunk_size_(chunk_size)
		, nchunksx_(num_chunks.get<0>())
		, nchunksy_(num_chunks.get<1>())
		, nchunksz_(num_chunks.get<2>())
		, total_nchunks_(nchunksx_ * nchunksy_ * nchunksz_)
		, grid_offset_(grid_offset)
        , format_(format)
    { initialize_chunks(); }

	chunked_voxel_storage(double ox, double oy, double oz, double d, size_t dimx, size_t dimy, size_t dimz, size_t chunk_size, voxel_desc_t format = bit_t())
		// to be overwritten in function body
		: voxel_grid(ox, oy, oz, d, dimx, dimy, dimz)
		, bounds_locked_(false)
		, chunk_size_(chunk_size)
		, nchunksx_(0)
		, nchunksy_(0)
		, nchunksz_(0)
		, total_nchunks_(0)
        , format_(format)
	{
		if (!chunk_size || d <= 0) throw std::invalid_argument("Invalid voxel or chunk size");
		// NB: Floor is necessary here as conversion to long does trunc()
		grid_offset_ = (origin_ / (d * chunk_size_)).floor().as<long>();

		// align origin to global chunk grid
		auto aligned_origin = grid_offset_.as<double>() * (d_ * chunk_size_);
		auto origin_difference_in_voxels = ((origin() - aligned_origin) / d).ceil().as<size_t>();

		origin_.get<0>() = ox_ = aligned_origin.get<0>();
		origin_.get<1>() = oy_ = aligned_origin.get<1>();
		origin_.get<2>() = oz_ = aligned_origin.get<2>();

		// increase dimensions to account for shifted origin
		dimx_ += origin_difference_in_voxels.get<0>();
		dimy_ += origin_difference_in_voxels.get<1>();
		dimz_ += origin_difference_in_voxels.get<2>();

		// align voxel extents to chunk grid
		nchunksx_ = integer_ceil_div(dimx_, chunk_size_);
		nchunksy_ = integer_ceil_div(dimy_, chunk_size_);
		nchunksz_ = integer_ceil_div(dimz_, chunk_size_);

		dimx_ = nchunksx_ * chunk_size_;
		dimy_ = nchunksy_ * chunk_size_;
		dimz_ = nchunksz_ * chunk_size_;

		total_nchunks_ = nchunksx_ * nchunksy_ * nchunksz_;
        initialize_chunks();
	}

	void lock_bounds() {
		bounds();
		bounds_locked_ = true;
	}

	void unlock_bounds() {
		bounds_locked_ = false;
	}


	void Set(const vec_n<3, size_t>& xyz) {
		vec_n<3, size_t> cxyz = xyz / chunk_size_;
		auto c = get_or_create_chunk(cxyz);
		if (!c->is_explicit()) {
			auto c2 = c->make_explicit(next_slot());
			c = c2;
			set_chunk(cxyz, c2);
		}
		c->Set(xyz - cxyz * chunk_size_);
	}

	void Set(const vec_n<3, size_t>& xyz, void* v) {
		vec_n<3, size_t> cxyz = xyz / chunk_size_;
		auto c = get_or_create_chunk(cxyz);
		if (!c->is_explicit()) {
			auto c2 = c->make_explicit(next_slot());
			c = c2;
			set_chunk(cxyz, c2);
		}
		c->Set(xyz - cxyz * chunk_size_, v);
	}
    void Set(const vec_n<3,size_t>& xyz,const voxel_value_buffer& value) {
        value_type().validate_value_buffer();
        auto copy=value;
        Set(xyz,copy.data());
    }

	chunked_voxel_storage* boolean_union(const chunked_voxel_storage* other_) {
		const chunked_voxel_storage* other = (const chunked_voxel_storage*) other_;
		return boolean_operation(other, OP_UNION);
	}

	chunked_voxel_storage* boolean_subtraction(const chunked_voxel_storage* other_) {
		const chunked_voxel_storage* other = (const chunked_voxel_storage*)other_;
		return boolean_operation(other, OP_SUBTRACTION);
	}

	chunked_voxel_storage* boolean_intersection(const chunked_voxel_storage* other_) {
		const chunked_voxel_storage* other = (const chunked_voxel_storage*)other_;
		return boolean_operation(other, OP_INTERSECTION);
	}

	void boolean_union_inplace(const chunked_voxel_storage* other_) {
		const chunked_voxel_storage* other = (const chunked_voxel_storage*)other_;
		boolean_operation(other, OP_UNION, true);
	}

	void boolean_subtraction_inplace(const chunked_voxel_storage* other_) {
		const chunked_voxel_storage* other = (const chunked_voxel_storage*)other_;
		boolean_operation(other, OP_SUBTRACTION, true);
	}

	void boolean_intersection_inplace(const chunked_voxel_storage* other_) {
		const chunked_voxel_storage* other = (const chunked_voxel_storage*)other_;
		boolean_operation(other, OP_INTERSECTION, true);
	}





	const std::array< vec_n<3, size_t>, 2 >& bounds() const {
		if (base_ || bounds_locked_) {
			return bounds_;
		}

		const size_t mi = std::numeric_limits<size_t>::min();
		const size_t ma = std::numeric_limits<size_t>::max();

		decltype(bounds_) temp_bounds;

		temp_bounds[0] = vec_n<3, size_t>(ma, ma, ma);
		temp_bounds[1] = vec_n<3, size_t>(mi, mi, mi);

		BEGIN_LOOP(size_t(0), nchunksx_, 0U, nchunksy_, 0U, nchunksz_)
			if (get_chunk(ijk) != nullptr && get_chunk(ijk)->count() > 0) {
				vec_n<3, size_t> offset = ijk * chunk_size_;

				std::array< vec_n<3, size_t>, 2 > other_bounds = get_chunk(ijk)->bounds();
				other_bounds[0] += offset;
				other_bounds[1] += offset;

				temp_bounds[0].inplace_minimum(other_bounds[0]);
				temp_bounds[1].inplace_maximum(other_bounds[1]);
			}
		END_LOOP;

		bounds_ = temp_bounds;

		return bounds_;
	}

	void write(file_part p, std::ostream& os) {
		if (p == file_part_index) {
			BEGIN_LOOP(size_t(0), nchunksx_, 0U, nchunksy_, 0U, nchunksz_)
				char w = 0;
				auto c = get_chunk(ijk);
				w = c != nullptr;
				if (c && !c->is_explicit()) {
					w++;
				}
				os.put(w);
			END_LOOP;
		} else if (p == file_part_contents) {
			BEGIN_LOOP(size_t(0), nchunksx_, 0U, nchunksy_, 0U, nchunksz_)
				auto c = get_chunk(ijk);
				if (c && c->is_explicit()) {
					c->write(p, os);
				}
			END_LOOP;
		} else if (p == file_part_primitives) {
			BEGIN_LOOP(size_t(0), nchunksx_, 0U, nchunksy_, 0U, nchunksz_)
				auto c = get_chunk(ijk);
				if (c && !c->is_explicit()) {
					c->write(p, os);
					os << std::endl;
				}
			END_LOOP;
		} else if (p == file_part_meta) {
			os << "CHUNK2" << std::endl
				<< d_ << std::endl
				<< chunk_size_ << std::endl
				<< origin_.get<0>() << ";" << origin_.get<1>() << ";" << origin_.get<2>() << std::endl
				<< nchunksx_ << ";" << nchunksy_ << ";" << nchunksz_ << std::endl;
		}
	}



public:
	set_voxel_iterator begin() {
		size_t i0, j0, k0, i1, j1, k1;
		bounds()[0].tie(i0, j0, k0);
		bounds()[1].tie(i1, j1, k1);

		BEGIN_LOOP_I(i0, i1, j0, j1, k0, k1)
			if (Get(ijk)) {
				return set_voxel_iterator(this, ijk);
			}
		END_LOOP;

		return end();
	}

	set_voxel_iterator end() {
		return set_voxel_iterator(this, bounds()[1] + vec_n<3, size_t>(1U, 1U, 1U));
	}

	void obj_export(std::ostream& fs, bool with_components = true, bool use_value = false, bool with_vertex_normals = false);
	void obj_export(obj_export_helper& fs, bool with_components = true, bool use_value = false, bool with_vertex_normals = false);


    chunked_voxel_storage(const chunked_voxel_storage&) = delete;
    chunked_voxel_storage& operator=(const chunked_voxel_storage&) = delete;
    ~chunked_voxel_storage() {
        if (!base_) {
            for (size_t i = 0; i < total_nchunks_; ++i) delete chunks_[i];
        }
    }
    voxel_desc_t value_type() const { return format_; }
    bool has_value_type(const voxel_desc_t& desc) const { return format_==desc; }
    int value_bits() const { return static_cast<int>(format_.get_size_in_bits()); }
    vec_n<3, size_t> extents() const { return make_vec(dimx_, dimy_, dimz_); }
    const std::array<vec_n<3, size_t>, 2>& original_bounds() const { return base_ ? base_->bounds() : bounds(); }
    chunked_voxel_storage* base() const { return base_; }
    chunked_voxel_storage* empty_copy() const { return empty_copy_as(&format_); }
    chunked_voxel_storage* empty_copy_as(const voxel_desc_t* fmt) const {
        return new chunked_voxel_storage(grid_offset_, d_, chunk_size_, num_chunks(), *fmt);
    }
    chunked_voxel_storage* copy(void* = nullptr) const {
        auto result = std::unique_ptr<chunked_voxel_storage>(empty_copy());
        for (size_t i = 0; i < total_nchunks_; ++i) if (chunks_[i]) result->chunks_[i] = chunks_[i]->copy();
        return result.release();
    }
    chunked_voxel_storage* copy_as(voxel_desc_t* fmt, void* = nullptr) const {
        if (has_value_type(*fmt)) return copy();
        if (*fmt != bit_t{}) throw std::runtime_error("Only conversion to bits is supported");
        auto result = std::unique_ptr<chunked_voxel_storage>(empty_copy_as(fmt));
        for (size_t i = 0; i < total_nchunks_; ++i) if (chunks_[i]) result->chunks_[i] = chunks_[i]->copy_as(fmt);
        return result.release();
    }
    voxel_chunk* get_or_create_chunk(const vec_n<3, size_t>& ijk) {
        validate_chunk_index(ijk);
        auto& c = chunks_[ijk.get(0) + ijk.get(1) * nchunksx_ + ijk.get(2) * nchunksx_ * nchunksy_];
        if (!c) {
            auto O = origin_ + (ijk * chunk_size_).as<double>() * d_;
            if (has_value_type(bit_t{})) { c = new continuous_voxel_storage<bit_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_); }
            else if (has_value_type(voxel_uint8_t{})) { c = new continuous_voxel_storage<voxel_uint8_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_); }
            else if (has_value_type(voxel_uint32_t{})) { c = new continuous_voxel_storage<voxel_uint32_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_); }
            else if (has_value_type(normal_and_curvature_t{})) { c = new continuous_voxel_storage<normal_and_curvature_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_); }
            else if (has_value_type(eigenvalues_t{})) { c = new continuous_voxel_storage<eigenvalues_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_); }
            else if (has_value_type(voxel_float32_t{})) { c = new continuous_voxel_storage<voxel_float32_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_); }
            else { throw std::runtime_error("Unsupported voxel format"); }
        }
        return c;
    }
    void ensure_continuous_chunk(const vec_n<3, size_t>& index) {
        auto c = get_or_create_chunk(index);
        if (!c->is_explicit()) set_chunk(index, c->make_explicit());
    }

    // Requires the allocation phase to have materialized this chunk already.
    void merge_chunk_occupancy(const vec_n<3, size_t>& index, const unsigned char* mask) {
        auto c = get_chunk(index);
        if (!c || !c->is_explicit()) throw std::logic_error("Occupancy import requires a continuous chunk");
        if (has_value_type(bit_t{})) { static_cast<continuous_voxel_storage<bit_t>*>(c)->merge_occupancy(mask); }
        else if (has_value_type(voxel_uint8_t{})) { static_cast<continuous_voxel_storage<voxel_uint8_t>*>(c)->merge_occupancy(mask); }
        else if (has_value_type(voxel_uint32_t{})) { static_cast<continuous_voxel_storage<voxel_uint32_t>*>(c)->merge_occupancy(mask); }
        else if (has_value_type(normal_and_curvature_t{})) { static_cast<continuous_voxel_storage<normal_and_curvature_t>*>(c)->merge_occupancy(mask); }
        else if (has_value_type(eigenvalues_t{})) { static_cast<continuous_voxel_storage<eigenvalues_t>*>(c)->merge_occupancy(mask); }
        else if (has_value_type(voxel_float32_t{})) { static_cast<continuous_voxel_storage<voxel_float32_t>*>(c)->merge_occupancy(mask); }
        else { throw std::runtime_error("Unsupported voxel format"); }
    }

    static chunked_voxel_storage* make(chunked_voxel_storage* source, size_t i, size_t n) {
        auto result = source->empty_copy();
        arena_vector<voxel_chunk*>().swap(result->owned_chunks_);
        result->chunks_ = source->chunks_;
        result->base_ = source;
        result->bounds_ = source->bounds();
        auto width = result->bounds_[1].get(0) - result->bounds_[0].get(0) + 1;
        result->bounds_[0].get(0) += i * (width / n);
        if (i + 1 < n) result->bounds_[1].get(0) = result->bounds_[0].get(0) + width / n - 1;
        return result;
    }
	inline voxel_chunk* get_chunk(const vec_n<3, size_t>& ijk) const {
		validate_chunk_index(ijk);
		const size_t& i = ijk.get<0>();
		const size_t& j = ijk.get<1>();
		const size_t& k = ijk.get<2>();

		voxel_chunk*& c = chunks_[i + j * nchunksx_ + k * nchunksx_ * nchunksy_];
		return c;
	}

	bool Get(const vec_n<3, size_t>& xyz) const {
		vec_n<3, size_t> cxyz = xyz / chunk_size_;
		voxel_chunk* c = get_chunk(cxyz);
		if (c == nullptr) {
			return false;
		}
		return c->Get(xyz - cxyz * chunk_size_);
	}

	void Get(const vec_n<3, size_t>& xyz, void* loc) const {
		vec_n<3, size_t> cxyz = xyz / chunk_size_;
		voxel_chunk* c = get_chunk(cxyz);
		if (c == nullptr) {
			std::memset(loc, 0, (value_bits() + 7) / 8);
		} else {
			c->Get(xyz - cxyz * chunk_size_, loc);
		}
	}
    void Get(const vec_n<3,size_t>& xyz,voxel_value_buffer& value) const {
        value_type().validate_value_buffer();
        value.fill(0);
        Get(xyz,value.data());
    }

	void set_chunk(const vec_n<3, size_t>& ijk, voxel_chunk* s) {
		validate_chunk_index(ijk);
        if(s && !has_value_type(s->value_type()))
            throw std::invalid_argument("Chunk value type does not match storage");
		const size_t& i = ijk.get<0>();
		const size_t& j = ijk.get<1>();
		const size_t& k = ijk.get<2>();

		auto& previous = chunks_[i + j * nchunksx_ + k * nchunksx_ * nchunksy_];
		if (previous != s) delete previous;
		previous = s;
	}

	void chunk_extents(const vec_n<3, size_t> ijk, std::array< vec_n<3, size_t>, 2 >& out) {
		out[0] = ijk * chunk_size_;
		out[1] = out[0] + (chunk_size_ - 1);
	}

	std::vector< vec_n<3, size_t> > empty_chunks() const {
		std::vector< vec_n<3, size_t> > ret;
		BEGIN_LOOP(size_t(0), nchunksx_, 0U, nchunksy_, 0U, nchunksz_)
			if (get_chunk(ijk) == nullptr) {
				ret.push_back(ijk);
			}
		END_LOOP;
		return ret;
	}

	std::vector< vec_n<3, size_t> > empty_chunks_in(const std::array< vec_n<3, size_t>, 2 >& r, size_t ignore_dim) const {
		// voxel index
		std::vector< vec_n<3, size_t> > ret;

		const vec_n<3, size_t>& ijk0 = r[0];
		const vec_n<3, size_t>& ijk1 = r[1];

		// chunk index
		vec_n<3, size_t> c0 = ijk0 / chunk_size_;
		vec_n<3, size_t> c1 = ijk1 / chunk_size_;

		/*
		// tfk: is this still necessary?
		for (size_t i = 0; i < 3; ++i) {
			if (i != ignore_dim && c0.get(i) == c1.get(i)) {
				// tfk: might still be on the exact edges of the single chunk, but unlikely enough to ignore
				return ret;
			}
		}
		*/

		// index in chunk
		vec_n<3, size_t> m0 = ijk0 % chunk_size_;
		vec_n<3, size_t> m1 = ijk1 % chunk_size_;

		// index in chunk on edge -> 1
		vec_n<3, size_t> m0_0 = (m0 != 0U).template as<size_t>();
		vec_n<3, size_t> m1_0 = (m1 != (chunk_size_ - 1U)).template as<size_t>();

		// direction ortho to plane not shifted
		m0_0.get(ignore_dim) = 0;
		m1_0.get(ignore_dim) = 0;

		// shifted chunk index
		// tfk: don't subtract from unsigned int
		// c0 += m0_0;
		// c1 -= m1_0;

		size_t c0_x, c0_y, c0_z, c1_x, c1_y, c1_z, m0_0_x, m0_0_y, m0_0_z, m1_0_x, m1_0_y, m1_0_z;
		c0.tie(c0_x, c0_y, c0_z);
		c1.tie(c1_x, c1_y, c1_z);
		m0_0.tie(m0_0_x, m0_0_y, m0_0_z);
		m1_0.tie(m1_0_x, m1_0_y, m1_0_z);

		auto ijk = vec_n<3, size_t>();
		auto& i = ijk.get<0>();
		auto& j = ijk.get<1>();
		auto& k = ijk.get<2>();

		for (i = c0_x; i <= c1_x; ++i) {
			if (i == c0_x && m0_0_x) continue;
			if (i == c1_x && m1_0_x) continue;
			for (j = c0_y; j <= c1_y; ++j) {
				if (j == c0_y && m0_0_y) continue;
				if (j == c1_y && m1_0_y) continue;
				for (k = c0_z; k <= c1_z; ++k) {
					if (k == c0_z && m0_0_z) continue;
					if (k == c1_z && m1_0_z) continue;

					if (get_chunk(ijk) == nullptr || !get_chunk(ijk)->is_explicit()) {
						ret.push_back(ijk);
					}
				}
			}
		}

		return ret;
	}


    void create_constant(vec_n<3, size_t> c, size_t value) {
        if (get_chunk(c)) throw std::runtime_error("Chunk already exists");
        auto O = origin_ + (c * chunk_size_).as<double>() * d_;
        if (has_value_type(bit_t{})) { set_chunk(c, new constant_voxel_storage<bit_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, value)); }
        else if (has_value_type(voxel_uint8_t{})) { set_chunk(c, new constant_voxel_storage<voxel_uint8_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, value)); }
        else if (has_value_type(voxel_uint32_t{})) { set_chunk(c, new constant_voxel_storage<voxel_uint32_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, value)); }
        else if (has_value_type(normal_and_curvature_t{})) { set_chunk(c, new constant_voxel_storage<normal_and_curvature_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, value)); }
        else if (has_value_type(eigenvalues_t{})) { set_chunk(c, new constant_voxel_storage<eigenvalues_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, value)); }
        else if (has_value_type(voxel_float32_t{})) { set_chunk(c, new constant_voxel_storage<voxel_float32_t>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, value)); }
        else { throw std::runtime_error("Unsupported voxel format"); }
    }



    template <typename T>
    bool create_plane(vec_n<3, size_t> c, size_t axis, size_t offset) {
        auto existing = get_chunk(c);
        if (existing) {
            auto plane = dynamic_cast<planar_voxel_storage<T>*>(existing);
            if (!plane || plane->axis() != axis) return false;
            plane->add(offset);
        } else {
            auto O = origin_ + (c * chunk_size_).as<double>() * d_;
            set_chunk(c, new planar_voxel_storage<T>(O.get(0), O.get(1), O.get(2), d_, chunk_size_, chunk_size_, chunk_size_, axis, offset));
        }
        return true;
    }
    bool create_plane_primitive(vec_n<3, size_t> c, size_t axis, size_t offset) {
        if (has_value_type(bit_t{})) { return create_plane<bit_t>(c, axis, offset); }
        else if (has_value_type(voxel_uint8_t{})) { return create_plane<voxel_uint8_t>(c, axis, offset); }
        else if (has_value_type(voxel_uint32_t{})) { return create_plane<voxel_uint32_t>(c, axis, offset); }
        else if (has_value_type(normal_and_curvature_t{})) { return create_plane<normal_and_curvature_t>(c, axis, offset); }
        else if (has_value_type(eigenvalues_t{})) { return create_plane<eigenvalues_t>(c, axis, offset); }
        else if (has_value_type(voxel_float32_t{})) { return create_plane<voxel_float32_t>(c, axis, offset); }
        else { throw std::runtime_error("Unsupported voxel format"); }
    }


	long long unsigned int count() const {
		long long unsigned int n = 0;
        if (base_) {
            for (auto it = const_cast<chunked_voxel_storage*>(this)->begin(); it != const_cast<chunked_voxel_storage*>(this)->end(); ++it) ++n;
            return n;
        }
		const size_t nchunks = nchunksx_ * nchunksy_ * nchunksz_;
		for (size_t i = 0; i < nchunks; ++i) {
			if (chunks_[i] != nullptr) {
				n += chunks_[i]->count();
			}
		}
		return n;
	}	
	size_t ray_intersect_n(const vec_n<3, size_t>& pos, const vec_n<3, size_t>& dir) {
		// @todo implement more efficiently for subtypes
		vec_n<3, size_t> p = pos;
		auto& e = bounds();
		size_t n = 0;
		while (true) {
			if (Get(p)) {
				n += 1;
			}
			p += dir;
			if ((p > e[1]).any()) {
				break;
			}
			if ((p < e[0]).any()) {
				break;
			}
		}
		return n;
	}

};

chunked_voxel_storage* storage_for(std::array< vec_n<3, double>, 2 >& bounds, size_t max_extents = 1024U, size_t padding = 0U, size_t chunk_size = 64U);

namespace {
	bool equal_pointed_to(int w, void* a, void* b) {
		uint8_t* A = (uint8_t*)a;
		uint8_t* B = (uint8_t*)b;
		for (int i = 0; i < w; ++i) {
			if (*A != *B) {
				return false;
			}
			++A, ++B;
		}
		return true;
	}

	bool is_zero(int w, void* a) {
		uint8_t* A = (uint8_t*)a;
		for (int i = 0; i < w; ++i) {
			if (*A != 0) {
				return false;
			}
			++A;
		}
		return true;
	}

	long long to_number(int w, void* a) {
		if (w == 4) {
			// @todo std::is_integral, std::is_signed, ...
            uint32_t value;
            std::memcpy(&value,a,sizeof(value));
            return value;
		} else {
			throw std::runtime_error("Not implemented");
		}
	}
}

namespace std {
	template <>
	struct iterator_traits<set_voxel_iterator> {
		typedef forward_iterator_tag iterator_category;
		typedef std::ptrdiff_t difference_type;
		typedef vec_n<3, size_t> value_type;
		typedef vec_n<3, size_t>& reference;
		typedef vec_n<3, size_t>* pointer;
	};
}

#endif
