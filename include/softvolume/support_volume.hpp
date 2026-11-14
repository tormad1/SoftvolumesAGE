#pragma once

#include <softvolume/softvolume.hpp>

namespace softvolume {

struct SupportVolumeResult {
    double boneVolume = 0.0;
    double fleshVolume = 0.0;
    double overlapVolume = 0.0;
    double netFleshVolume = 0.0;
    int columns = 0;
};

//estimate bone, flesh, and overlap volumes via vertical xy column quadrature
SupportVolumeResult measureSupportVolume(const Mesh &boneMesh, const Mesh &fleshMesh, double step = 0.02);

}
