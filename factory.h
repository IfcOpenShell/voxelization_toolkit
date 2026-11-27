#ifndef FACTORY_H
#define FACTORY_H

#include <boost/optional.hpp>
#include <boost/lexical_cast.hpp>

#include <thread>
#include <sstream>

class chunked_voxel_storage;

class factory {
private:
	size_t chunk_size_ = 128;
public:
	factory& chunk_size() {
		chunk_size_ = 128;
		return *this;
	}

	factory& chunk_size(size_t n) {
		chunk_size_ = n;
		return *this;
	}

	chunked_voxel_storage* create(double x1, double y1, double z1, double d, int nx, int ny, int nz);
};

#endif
