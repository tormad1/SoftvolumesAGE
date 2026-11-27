#pragma once

#include "softvolume/softvolume.hpp"
#include "reconstruction/surface_metric.hpp"
#include "reconstruction/volume_constraints.hpp"
#include <vector>

namespace softvolume::detail {

//gershgorin diagonal preconditioner |L| 1 + bendW |L| M^-1 |L| 1 keeping explicit live steps stable
//https://en.wikipedia.org/wiki/Preconditioner
//https://en.wikipedia.org/wiki/Gershgorin_circle_theorem
struct LiveMetric {
    SurfaceMetric sm;
    double bendW = 1e-4;
    Eigen::VectorXd invDiag;

    void build(const Mesh &m, double bendScale = 0.25);
    Eigen::MatrixXd gradient(const Eigen::MatrixXd &X) const;
};

//preconditioned live relaxation projecting unilateral contacts and scalar volume pressure
void advanceLive(Mesh &m, const LiveMetric &lm, const std::vector<ShellContact> &contacts, double targetVol, int steps);

}
