#pragma once

#include "softvolume/softvolume.hpp"
#include "reconstruction/volume_constraints.hpp"
#include <vector>

namespace softvolume::detail {

//first rough live solver attempt using plain explicit gradient descent (unstable on stiff biharmonic!)
void stepLiveNaive(Mesh &m, const std::vector<ShellContact> &contacts, double targetVol, int steps);

}
