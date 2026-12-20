#ifndef VOXEL_TRIANGLE_LAYOUT_H
#define VOXEL_TRIANGLE_LAYOUT_H
// Nine fractional/local vertex coordinates, then three integral grid-local
// offsets. Keeping these separate avoids losing a fractional boundary when an
// integer storage origin changes. No absolute coordinate is cast to int64.
#define VOXEL_TRIANGLE_VALUES 12
#endif
