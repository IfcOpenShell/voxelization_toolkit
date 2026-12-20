// Define VOXEL_KERNEL_INLINE before including.
#include "triangle_layout.h"
// Half-open triangle/box overlap using the 13 separating axes: three box axes,
// the triangle normal, and each triangle edge crossed with each box axis.
// Both passes use this predicate, so coarse rejection cannot discard fine hits.
VOXEL_KERNEL_INLINE double magnitude(const double x) { return x < 0 ? -x : x; }

VOXEL_KERNEL_INLINE int separated(const double ax, const double ay, const double az,
              const double v[9], const double halfSize) {
    const double r = halfSize * (magnitude(ax) + magnitude(ay) + magnitude(az));
    const double p = ax*v[0] + ay*v[1] + az*v[2];
    const double q = ax*v[3] + ay*v[4] + az*v[5];
    const double s = ax*v[6] + ay*v[7] + az*v[8];
    // A box is [-halfSize, halfSize) on every axis. Its projected upper
    // endpoint is excluded when a positive component selects an upper face;
    // its lower endpoint is excluded when a negative component does so.
    const bool upper_open = ax > 0 || ay > 0 || az > 0;
    const bool lower_open = ax < 0 || ay < 0 || az < 0;
    return (upper_open ? (p >= r && q >= r && s >= r) : (p > r && q > r && s > r))
        || (lower_open ? (p <= -r && q <= -r && s <= -r) : (p < -r && q < -r && s < -r));
}

VOXEL_KERNEL_INLINE int overlaps(const double *triangles, const int triangle,
             const double x, const double y, const double z, const double halfSize) {
    double v[9];
    const double ix = ::floor(x), iy = ::floor(y), iz = ::floor(z);
    const double ox = triangles[VOXEL_TRIANGLE_VALUES*triangle+9] - ix;
    const double oy = triangles[VOXEL_TRIANGLE_VALUES*triangle+10] - iy;
    const double oz = triangles[VOXEL_TRIANGLE_VALUES*triangle+11] - iz;
    for (int i = 0; i < 3; ++i) {
        v[3*i]   = ox + (triangles[VOXEL_TRIANGLE_VALUES*triangle + 3*i] - (x-ix));
        v[3*i+1] = oy + (triangles[VOXEL_TRIANGLE_VALUES*triangle + 3*i+1] - (y-iy));
        v[3*i+2] = oz + (triangles[VOXEL_TRIANGLE_VALUES*triangle + 3*i+2] - (z-iz));
    }
    if (separated(1,0,0,v,halfSize) || separated(0,1,0,v,halfSize) || separated(0,0,1,v,halfSize)) return 0;
    const double ex = v[3]-v[0], ey = v[4]-v[1], ez = v[5]-v[2];
    const double fx = v[6]-v[0], fy = v[7]-v[1], fz = v[8]-v[2];
    if (separated(ey*fz-ez*fy, ez*fx-ex*fz, ex*fy-ey*fx, v, halfSize)) return 0;
    for (int i = 0; i < 3; ++i) {
        const int j = (i+1)%3;
        const double dx = v[3*j]-v[3*i];
        const double dy = v[3*j+1]-v[3*i+1];
        const double dz = v[3*j+2]-v[3*i+2];
        if (separated(0,dz,-dy,v,halfSize) || separated(-dz,0,dx,v,halfSize) || separated(dy,-dx,0,v,halfSize)) return 0;
    }
    return 1;
}
