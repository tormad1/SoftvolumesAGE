#pragma once

#include "age/age.hpp"

namespace age::detail {

//recompute per-vertex normals from triangle faces
void computeNormals(Mesh &mesh);

//barycentric weights (u,v,w) of the closest point on triangle (a,b,c) to p
Vec3 closestBarycentric(const Vec3 &p, const Vec3 &a, const Vec3 &b, const Vec3 &c);

}
