#pragma once

#include <softvolume/softvolume.hpp>
#include <vector>

namespace softvolume {

struct SweptVolumeReport {
    double gained = 0.0;
    double lost = 0.0;
    std::vector<double> perVertex;
};

//measure per vertex volume gained or lost between two meshes with matching topology
SweptVolumeReport sweptVolumes(const Mesh &before, const Mesh &after);

//geodesic edge graph distances along mesh surface from seed vertices
std::vector<double> surfacePathDistances(const Mesh &m, const std::vector<int> &seeds);

}
