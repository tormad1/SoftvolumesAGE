#pragma once

#include "softvolume/softvolume.hpp"
#include <vector>

namespace softvolume::detail {

//raw signed tet volume (can be negative if inverted)
double signedVolumeRaw(const Mesh &m);

//analytic gradient dV / dx_i for every vertex of a closed triangle mesh
std::vector<Vec3> volumeGradient(const Mesh &m);

}
