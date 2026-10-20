#pragma once

#include "softvolume/softvolume.hpp"

namespace softvolume::detail {

struct Grid {
    Vec3 origin = Vec3::Zero();
    double cell = 0.05;
    Eigen::Vector3i size = Eigen::Vector3i::Zero();
    std::vector<double> values;

    int index(int x, int y, int z) const { return x + size.x() * (y + size.y() * z); }
    Vec3 point(int x, int y, int z) const { return origin + cell * Vec3(x, y, z); }
};

//recompute per-vertex normals from triangle faces
void computeNormals(Mesh &mesh);

//barycentric weights (u,v,w) of the closest point on triangle (a,b,c) to p
Vec3 closestBarycentric(const Vec3 &p, const Vec3 &a, const Vec3 &b, const Vec3 &c);

//flood fill from outer boundary so sealed air pockets inside become negative too
void fillInterior(Grid &grid);

//isosurface extraction via marching tetrahedra
Mesh extract(const Grid &grid, double iso = 0.0);

}
