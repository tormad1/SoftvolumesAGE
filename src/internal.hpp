#pragma once

#include "age/age.hpp"

namespace age::detail {

//recompute per-vertex normals from triangle faces
void computeNormals(Mesh &mesh);

}
