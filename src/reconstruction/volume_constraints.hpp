#pragma once

#include "softvolume/softvolume.hpp"
#include "reconstruction/surface_metric.hpp"
#include <vector>

namespace softvolume::detail {

struct ShellContact {
    int vert = -1;
    Vec3 target = Vec3::Zero();
    Vec3 normal = Vec3(0.0, 1.0, 0.0);
    bool pinned = false;
};

//raw signed tet volume (can be negative if inverted)
double signedVolumeRaw(const Mesh &m);

//analytic gradient dV / dx_i for every vertex of a closed triangle mesh
std::vector<Vec3> volumeGradient(const Mesh &m);

//compute outward contact forces for vertices violating unilateral targets or pinned sites
std::vector<Vec3> contactForces(const Mesh &m, const std::vector<ShellContact> &contacts, double stiff);

//active set projection enforcing contacts and shared volume pressure multiplier
double projectVolumeContacts(Mesh &m, const std::vector<ShellContact> &contacts, double targetVol, int iters = 10);

//schur complement contact + volume projection reusing factored shell stiffness
double projectFactoredContacts(Mesh &m, const PoseFactors &factors, const std::vector<ShellContact> &contacts, std::vector<unsigned char> &warmActive, double targetVol, int iters = 6);

//local 2 ring subspace contact projection for fast Adaptive updates
double projectLocalContacts(Mesh &m, const std::vector<ShellContact> &contacts, double targetVol, int iters = 6);

}
