#ifndef TRAVERSAL_H
#define TRAVERSAL_H

#include "storage.h"
#include "edge_detect.h"

#include <set>
#include <queue>
#include <deque>
#include <memory>
#include <cmath>
#include <limits>

struct DOF_XYZ {
	static const bool use_chunks = true;
	static const size_t dims = 3;
};

struct DOF_XY {
	static const bool use_chunks = false; // simpler this way, but probably not necessary
	static const size_t dims = 2;
};

struct POST_CHECK_ALWAYS {
	inline bool operator()(const vec_n<3, size_t>& pos) {
		return true;
	}
};

struct tagged_index {
	enum index_type {
		CHUNK, VOXEL
	};
	index_type which;
	vec_n<3, size_t> pos;
};

typedef std::pair<double, vec_n<3, size_t>> traversal_queue_elem_t;

template <int c>
struct queue_type {};

template<>
struct queue_type<6> {
	typedef std::deque<traversal_queue_elem_t, arena_allocator<traversal_queue_elem_t>> type;
};

struct smaller_distance {
	bool operator()(const traversal_queue_elem_t& lhs, const traversal_queue_elem_t& rhs) const {
		return lhs.first > rhs.first;
	}
};

struct smaller_distance_2 {
	bool operator()(const traversal_queue_elem_t& lhs, const traversal_queue_elem_t& rhs) const {
		return lhs.first < rhs.first;
	}
};

// A quick hack to match the deque interface
class pc_with_pb : public std::priority_queue<traversal_queue_elem_t, arena_vector<traversal_queue_elem_t>, smaller_distance> {
public:
	void push_back(const traversal_queue_elem_t& e) {
		push(e);
	}

	const traversal_queue_elem_t& front() const {
		return top();
	}

	void pop_front() {
		pop();
	}
};

class ms_with_pb : public std::multiset<traversal_queue_elem_t, smaller_distance_2, arena_allocator<traversal_queue_elem_t>> {
public:
	void push_back(const traversal_queue_elem_t& e) {
		insert(e);
	}

	const traversal_queue_elem_t& front() const {
		return *begin();
	}

	void pop_front() {
		erase(begin());
	}
};


template<>
struct queue_type<26> {
	typedef ms_with_pb type;
};

template <int CONNECTEDNESS = 6, typename DofT = DOF_XYZ, typename PostT = POST_CHECK_ALWAYS>
class visitor {
private:
	chunked_voxel_storage* storage_;
	chunked_voxel_storage* visited_;
	std::array<vec_n<3, size_t>, 2> bounds_;
	vec_n<3, size_t> extents_;
	multi_dim_array<int, 3> chunks_;
	bool is_chunked_;
	size_t chunk_size_;
	int search_value_;
	PostT post_condition_;

	static const int VOXEL_OUT_OF_BOUNDS = -1;
	static const int VOXEL_FALSE = 0;
	static const int VOXEL_TRUE = 1;
	
	static const int CHUNK_MIXED = -1;
	static const int CHUNK_EMPTY = 0;
	static const int CHUNK_FILLED = 1;

	int get_(const vec_n<3, size_t>& pos, bool v = false) {
		if (v) {
			return visited_->Get(pos) ? VOXEL_TRUE : VOXEL_FALSE;
		}

		if ((pos < bounds_[0]).any()) {
			return VOXEL_FALSE;
		}

		if ((pos > bounds_[1]).any()) {
			return VOXEL_FALSE;
		}

		return storage_->Get(pos) ? VOXEL_TRUE : VOXEL_FALSE;
	}

	bool is_visited_(const vec_n<3, size_t>& pos) {
		return get_(pos, true) == VOXEL_TRUE;
	}

	void set_visited_(const vec_n<3, size_t>& pos) {
		// std::cerr << " visited " << pos.format() << std::endl;
		visited_->Set(pos);
	}

	void set_visited_chunk_(const vec_n<3, size_t>& pos) {
		// std::cerr << " visited chunk " << pos.format() << std::endl;
		(visited_)->create_constant(pos, 1);
	}
	
	void init_(chunked_voxel_storage* storage) {
		storage_ = storage;
		visited_ = storage->empty_copy();
		bounds_ = storage->bounds();
		extents_ = storage->extents();
		is_chunked_ = false;

		chunked_voxel_storage* cvs;
		if ((cvs = storage)) {
			is_chunked_ = true;
			chunk_size_ = cvs->chunk_size();
			auto n = storage_->extents().ceil_div(cvs->chunk_size());
			size_t nx, ny, nz;
			n.tie(nx, ny, nz);
			chunks_.resize(nullptr, nx, ny, nz);
			BEGIN_LOOP(size_t(0), nx, 0U, ny, 0U, nz)
				auto c = cvs->get_chunk(ijk);
				chunks_.get(ijk.get<0>(), ijk.get<1>(), ijk.get<2>()) = CHUNK_MIXED;
				if (c == nullptr || c->count() == 0) {
					chunks_.get(ijk.get<0>(), ijk.get<1>(), ijk.get<2>()) = CHUNK_EMPTY;
				} else {
					// chunk_size_ ** 3
					auto sz = c->extents().get<0>() * c->extents().get<1>() * c->extents().get<2>();
					if (c->count() == sz) {
						chunks_.get(ijk.get<0>(), ijk.get<1>(), ijk.get<2>()) = CHUNK_FILLED;
					}
				}
			END_LOOP;
		}
	}

	double calc_distance(const vec_n<3, size_t>& a, const vec_n<3, size_t>& b) {
		if (CONNECTEDNESS == 6) {
			// Use manhattan distance
			return (b.as<int>() - a.as<int>()).abs().sum();
		} else if (CONNECTEDNESS == 26) {
			// this is not a euclidean distance, but rather
			// the sum of euclidean distances of the shortest
			// chain of voxel neighbours
			const auto d = (b.as<int>() - a.as<int>());
			int a = d.get<0>(), b = d.get<1>(), c = d.get<2>();
			if (a > b) {
				std::swap(a, b);
			}
			if (a > c) {
				std::swap(a, c);
			}
			if (b > c) {
				std::swap(b, c);
			}
			int ab = b - a;
			int bc = c - b;
			return std::sqrt(a * a + a * a + a * a) + std::sqrt(ab * ab + ab * ab) + bc;
		} else {
			return std::numeric_limits<double>::infinity();
		}
	}

	void chunk_neighbours_queue_add_(double current_depth, const vec_n<3, size_t>& previous_ijk, const vec_n<3, size_t>& cijk) {
		for (size_t i = 0; i < 3; ++i) {
			for (size_t j = 0; j < 2; ++j) {
				if (j == 0 && cijk.get(i) == 0) {
					went_out_of_bounds = true;
					continue;
				}
				
				auto cijk2 = cijk;

				if (j == 0) {
					cijk2.get(i) -= 1U;
				} else {
					cijk2.get(i) += 1U;
				}

				if (j == 1 && cijk2.get(i) >= chunks_.dimensions().at(i)) {
					went_out_of_bounds = true;
					continue;
				}

				auto v = chunks_.get(cijk2.get<0>(), cijk2.get<1>(), cijk2.get<2>());
				if (v == search_value_) {
					// neighbour chunk is same constant value
					// only a single voxel position within the chunk is added to queue
					auto lower = cijk2 * chunk_size_;
					queue.push_back({ current_depth + calc_distance(previous_ijk, lower), lower });
				} else if (v == CHUNK_MIXED) {
					// calculate neighbour plane
					// @todo is it necessary to cast to long here?
					auto lower = (cijk2 * chunk_size_).template as<long>();
					auto upper = ((cijk2 + 1U) * chunk_size_).template as<long>();
					if (j == 0) {
						lower.get(i) = upper.get(i) - 1;
					} else {
						upper.get(i) = lower.get(i) + 1;
					}
					BEGIN_LOOP2(lower, upper)
						if (get_(ijk.template as<size_t>()) == search_value_) {
							queue.push_back({ current_depth + calc_distance(previous_ijk, ijk.template as<size_t>()), ijk.template as<size_t>() });
						}
					END_LOOP;
				}
			}
		}
	}

	void neighbours_queue_add_(const traversal_queue_elem_t& current) {
		if (CONNECTEDNESS == 6) {
			for (size_t i = 0; i < 3; ++i) {
				for (size_t j = 0; j < 2; ++j) {
					if (j == 0 && current.second.get(i) == 0) {
						went_out_of_bounds = true;
						continue;
					}

					auto pos = current.second;

					if (j == 0) {
						pos.get(i)--;
					} else {
						pos.get(i)++;
					}

					if (j == 1 && (pos >= extents_).any()) {
						went_out_of_bounds = true;
						continue;
					}

					auto v = get_(pos);
					if (v == search_value_) {
						queue.push_back({ current.first + 1., pos });
					}
				}
			}
		} else if (CONNECTEDNESS == 26) {

			// std::vector<traversal_queue_elem_t> temp_queue;

			for (size_t i = 0; i < 3; ++i) {
				if (i == 0 && current.second.get(0) == 0) {
					went_out_of_bounds = true;
					continue;
				}
				for (size_t j = 0; j < 3; ++j) {
					if (j == 0 && current.second.get(1) == 0) {
						went_out_of_bounds = true;
						continue;
					}
					for (size_t k = 0; k < 3; ++k) {
						if (k == 0 && current.second.get(2) == 0) {
							went_out_of_bounds = true;
							continue;
						}

						if (i == 1 && j == 1 && k == 1) {
							continue;
						}

						auto pos = (current.second - make_vec<size_t>(1U, 1U, 1U)) + make_vec(i, j, k);

						if ((pos >= extents_).any()) {
							went_out_of_bounds = true;
							continue;
						}

						auto v = get_(pos);
						if (v == search_value_) {
							int manhattan_dist = (i != 1) + (j != 1) + (k != 1);
							static const double manhatten_to_euclidian[] = { 0., 1., sqrt(2.), sqrt(3.) };
							const double d = manhatten_to_euclidian[manhattan_dist];
							// std::cout << "+ " << (current.first + d) << " " << pos.format() << std::endl;
							queue.push_back({ current.first + d, pos });
						}						
					}
				}
			}

			// Insert smallest distances first.
			/*std::sort(temp_queue.begin(), temp_queue.end(), [](const traversal_queue_elem_t& a, const traversal_queue_elem_t& b) {
				return a.first < b.first;
			});

			for (auto& e : temp_queue) {
				queue.push_back(e);
			}*/

		}
	}

	template <typename Fn>
	void process_(Fn fn, const traversal_queue_elem_t& pos) {
		if (is_visited_(pos.second)) {
			return;
		}

		if (max_depth && pos.first - 1.e-9 > max_depth.get()) {
			return;
		}

		auto c = pos.second / chunk_size_;
		if (!max_depth && DofT::use_chunks && is_chunked_ && chunks_.get(c.template get<0>(), c.template get<1>(), c.template get<2>()) != CHUNK_MIXED) {
			auto lower = c * chunk_size_;
			auto upper = (c + 1U) * chunk_size_;

			fn(tagged_index{ tagged_index::CHUNK, c });

			chunk_neighbours_queue_add_(pos.first, pos.second, c);
			set_visited_chunk_(c);
		} else if (post_condition_(pos.second)) {
			depth = pos.first;
			fn(tagged_index{ tagged_index::VOXEL, pos.second });

			neighbours_queue_add_(pos);
			set_visited_(pos.second);
		}
	}

public:
	double depth = std::numeric_limits<double>::quiet_NaN();

	// @todo max_depth doesn't work correctly with implicit voxel storage
	boost::optional<double> max_depth;
	typename queue_type<CONNECTEDNESS>::type queue;
	bool went_out_of_bounds;

	visitor() : post_condition_(POST_CHECK_ALWAYS()), visited_(nullptr) {}
	explicit visitor(const PostT& p) : post_condition_(p), visited_(nullptr) {}

	template <typename Fn>
	void operator()(Fn fn, chunked_voxel_storage* storage, const vec_n<3, size_t>& seed) {
		init_(storage);
		went_out_of_bounds = false;

		search_value_ = get_(seed);
		queue.clear();
		process_(fn, { 0, seed });

		while (!queue.empty()) {
			const traversal_queue_elem_t& current = queue.front();
			process_(fn, current);
			queue.pop_front();
		}		
	}

	template <typename Fn>
	void operator()(Fn fn, chunked_voxel_storage* storage, chunked_voxel_storage* seed) {
		init_(storage);
		went_out_of_bounds = false;
		
		queue.clear();

		bool first = true;
		for (const auto& pos : *seed) {
			auto v = get_(pos);
			if (!first && v != search_value_) {
				throw std::runtime_error("Valuation for seed not constant");
			}
			search_value_ = v;
			// I'm not entirely certain of this, but it necessary to keep
			// the queue in sorted order.
			process_(fn, { 0, pos });
			// queue.push_back({ 0, pos });
			first = false;
		}

		// std::cerr << "Search value " << search_value_ << std::endl;

		double last_d = -1.;

		while (!queue.empty()) {
			const traversal_queue_elem_t& current = queue.front();
			/*
			std::cout << current.first << " " << current.second.format() << std::endl;
			double d = current.first;
			if (d < last_d) {
				// throw std::runtime_error("unordered queue detected");
			}
			last_d = d;
			*/
			process_(fn, current);
			queue.pop_front();
		}
	}

	chunked_voxel_storage* get_visited() const {
		return visited_;
	}
	
	void set_postcondition(const PostT& fn) {
		post_condition_ = fn;
	}

	~visitor() {
		delete visited_;
	}
};

class query_leftmost {
public:
	vec_n<3, size_t> operator()(chunked_voxel_storage* storage) const {
		size_t i0, i1, j0, j1, k0, k1;
		storage->bounds()[0].tie(i0, j0, k0);
		storage->bounds()[1].tie(i1, j1, k1);

		for (size_t j = j0; j <= j1; ++j) {
			for (size_t k = k0; k <= k1; ++k) {
				auto v = make_vec(i0, j, k);
				if (storage->Get(v)) {
					return v;
				}
			}
		}

		throw std::runtime_error("query yields no result");
	}
};

class keep_outmost : public post_process {
public:
	static const bool UNION_INPUT = false;

	chunked_voxel_storage * operator()(chunked_voxel_storage* storage) {
		visitor<> v;
		auto seed = query_leftmost()(storage);
		chunked_voxel_storage* output = storage->empty_copy();
		size_t processed = 0;
		v([this, output, &processed, &v](const tagged_index& pos) {
			if (pos.which == tagged_index::VOXEL) {
				output->Set(pos.pos);
			} else {
				(output)->create_constant(pos.pos, 1U);
			}
			processed++;
			progress(static_cast<float>(processed) / (processed + v.queue.size()));
		}, storage, seed);
		
		progress(1.);

		return output;
	}
};

// Distances are in voxel-index units. A cube has an odd side length.
struct component_search {
    boost::optional<int> cube_size;
    boost::optional<int> manhattan_distance;
    boost::optional<double> euclidean_distance;

    void validate() const {
        if (int(bool(cube_size)) + int(bool(manhattan_distance)) + int(bool(euclidean_distance)) > 1)
            throw std::invalid_argument("Specify only one component search range");
        if (cube_size && (*cube_size < 1 || *cube_size % 2 == 0))
            throw std::invalid_argument("cube_size must be a positive odd integer");
        if (manhattan_distance && *manhattan_distance < 0)
            throw std::invalid_argument("manhattan_distance must be non-negative");
        if (euclidean_distance && (!std::isfinite(*euclidean_distance) || *euclidean_distance < 0))
            throw std::invalid_argument("euclidean_distance must be finite and non-negative");
    }
};

namespace {
	template <typename Fn>
	void face_connected_components(chunked_voxel_storage* storage, Fn fn) {
		std::unique_ptr<chunked_voxel_storage> owned_copy(storage->copy());
		auto storage_copy = owned_copy.get();
		while (storage_copy->count() > 0) {
			auto seed = query_leftmost()(storage_copy);
			
			std::unique_ptr<chunked_voxel_storage> owned_output(storage_copy->empty_copy());
			auto output = owned_output.get();

            visitor<> v;
            v([output](const tagged_index& pos) {
                if (pos.which == tagged_index::VOXEL) output->Set(pos.pos);
                else output->create_constant(pos.pos, 1U);
            }, storage_copy, seed);

			fn(output);

			storage_copy->boolean_subtraction_inplace(output);

		}
	}
}

namespace {
    template <typename Fn>
    void connected_components(chunked_voxel_storage* storage, Fn fn, const component_search& search = {}) {
        search.validate();
        // Preserve the chunk-accelerated face traversal for the default bit grid.
        if (!search.cube_size && !search.manhattan_distance && !search.euclidean_distance &&
            storage->has_value_type(bit_t{})) {
            face_connected_components(storage, fn);
            return;
        }
        if (!storage->count()) return;
        const double radius = search.cube_size ? double(*search.cube_size / 2) :
            search.euclidean_distance ? *search.euclidean_distance : double(search.manhattan_distance.get_value_or(1));
        const auto bounds = storage->bounds();
        bit_t bits;
        std::unique_ptr<chunked_voxel_storage> visited(storage->empty_copy_as(&bits));
        std::deque<vec_n<3,size_t>> queue;
        voxel_value_buffer value;
        for (const auto seed : *storage) {
            if (visited->Get(seed)) continue;
            std::unique_ptr<chunked_voxel_storage> output(storage->empty_copy());
            visited->Set(seed);
            queue.push_back(seed);
            while (!queue.empty()) {
                const auto p = queue.front(); queue.pop_front();
                if (storage->has_value_type(bit_t{})) output->Set(p);
                else { storage->Get(p, value); output->Set(p, value); }
                vec_n<3,size_t> lo, hi;
                for (size_t d=0; d<3; ++d) {
                    const size_t left = p.get(d) - bounds[0].get(d), right = bounds[1].get(d) - p.get(d);
                    lo.get(d) = p.get(d) - (radius >= double(left) ? left : size_t(radius));
                    hi.get(d) = p.get(d) + (radius >= double(right) ? right : size_t(radius));
                }
                for (size_t x=lo.get(0); x<=hi.get(0); ++x)
                    for (size_t y=lo.get(1); y<=hi.get(1); ++y)
                        for (size_t z=lo.get(2); z<=hi.get(2); ++z) {
                            const auto q = make_vec(x,y,z);
                            if (visited->Get(q) || !storage->Get(q)) continue;
                            const double dx = double(x)-double(p.get(0)), dy = double(y)-double(p.get(1)), dz = double(z)-double(p.get(2));
                            if (search.euclidean_distance) {
                                if (std::hypot(dx,dy,dz) > radius) continue;
                            } else if (!search.cube_size && std::abs(dx)+std::abs(dy)+std::abs(dz) > radius) continue;
                            visited->Set(q);
                            queue.push_back(q);
                        }
            }
            fn(output.get());
        }
    }

    // Caller owns the returned grid. Empty cells remain zero; labels start at 1.
    chunked_voxel_storage* label_components(chunked_voxel_storage* storage, const component_search& search = {}) {
        search.validate();
        voxel_uint32_t format;
        std::unique_ptr<chunked_voxel_storage> labels(storage->empty_copy_as(&format));
        uint32_t label = 0;
        connected_components(storage, [&](chunked_voxel_storage* component) {
            if (label == std::numeric_limits<uint32_t>::max()) throw std::overflow_error("Too many components");
            ++label;
            for (const auto p : *component) labels->Set(p, &label);
        }, search);
        return labels.release();
    }
}

class traversal_voxel_filler : public post_process {
public:
	static const bool UNION_INPUT = false;
	
	chunked_voxel_storage* output;
	bool start_outside;
	bool invert;
	bool subtract_input;
    bool test_bounds = true;
    boost::optional<vec_n<3,size_t>> seed;

	traversal_voxel_filler() : output(nullptr), start_outside(false), invert(true), subtract_input(true) {}

	chunked_voxel_storage* operator()(chunked_voxel_storage* storage) {
		if ((storage->extents()==size_t(0)).any() || (storage->count() == 0 && (!start_outside || test_bounds))) {
			// Don't attempt to fill empty surface
			return storage->copy();
		}

		if (start_outside && test_bounds && (storage->bounds()[0] == make_vec<size_t>(0, 0, 0)).all()) {
			throw std::runtime_error("Not enough padding for outside fill");
		}

		visitor<> v;
        auto seed_index = seed ? *seed : start_outside
            ? (test_bounds ? storage->bounds()[0] - make_vec<size_t>(1,1,1) : make_vec<size_t>(0,0,0))
			: (storage->bounds()[0] + storage->bounds()[1]) / 2U;

		if ((seed_index >= storage->extents()).any()) {
			throw std::runtime_error("Not enough padding for outside fill");
		}

        if(seed && storage->Get(seed_index)) throw std::runtime_error("Selected fill seed is occupied");
		// Make sure seed is 0
		while (storage->Get(seed_index)) {
            if(++seed_index.get<0>() >= storage->extents().get<0>())
                throw std::runtime_error("No empty voxel found for fill seed");
		}

		if (output == nullptr) {
			output = storage->empty_copy();
		}

		size_t processed = 0;
		v([this, &processed, &v](const tagged_index& pos) {
			if (pos.which == tagged_index::VOXEL) {
				this->output->Set(pos.pos);
				processed++;
			} else {
				(output)->create_constant(pos.pos, 1U);
				const auto cs = (output)->chunk_size();
				processed += cs * cs * cs;
			}
			
			progress(static_cast<float>(processed) / (processed + v.queue.size()));

		}, storage, seed_index);

		if (start_outside && test_bounds && !v.went_out_of_bounds) {
			throw std::runtime_error("Failed to select seed out of voxel volume");
		}

		if (v.went_out_of_bounds && invert) {
			// Invert if we detect we detect left storage bounds

			chunked_voxel_storage* inverted = output->inverted();
			
			if (subtract_input) {
				// Subtract original to detect if we have an empty volume
				inverted->boolean_subtraction_inplace(storage);
			}

			/*
			// Empty result should not be an issue
			if (inverted->count() == 0) {
				throw std::runtime_error("Empty volume");
			}*/

			delete output;
			output = inverted;
		}
		
		progress(1.);

		return output;
	}
};

class traversal_voxel_filler_separate_components : public post_process {
public:
	static const bool UNION_INPUT = false;

	chunked_voxel_storage * operator()(chunked_voxel_storage* storage) {
		traversal_voxel_filler filler;
		// Same output is re-used to remove the need for boolean union
		filler.output = storage->empty_copy();

		connected_components(storage, [&filler](chunked_voxel_storage* c) {
			filler(c);
		});

		return filler.output;
	}
};

class traversal_voxel_filler_inverse : public post_process {
public:
	static const bool UNION_INPUT = false;

	chunked_voxel_storage * operator()(chunked_voxel_storage* storage) {
		traversal_voxel_filler filler;
		filler.start_outside = true;
		// @todo why were these set to none?
		// filler.progress_callback = boost::none;
		return filler(storage);
	}
};


class traversal_voxel_filler_inverse_with_input : public post_process {
public:
	static const bool UNION_INPUT = false;

	chunked_voxel_storage * operator()(chunked_voxel_storage* storage) {
		traversal_voxel_filler filler;
		filler.start_outside = true;
		filler.subtract_input = false;
		// @todo why were these set to none?
		// filler.progress_callback = boost::none;
		return filler(storage);
	}
};

class traversal_voxel_filler_inverted : public post_process {
public:
	static const bool UNION_INPUT = false;

	chunked_voxel_storage * operator()(chunked_voxel_storage* storage) {
		traversal_voxel_filler filler;
		filler.start_outside = true;
		filler.invert = false;
		// filler.progress_callback = boost::none;
		return filler(storage);
	}
};

#endif
