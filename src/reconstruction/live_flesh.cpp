#include "reconstruction/live_flesh.hpp"
#include "internal.hpp"
#include "reconstruction/surface_metric.hpp"

#include <algorithm>
#include <cmath>

namespace softvolume::detail {

//explicit gradient descent on cotangent + biharmonic energy
//https://en.wikipedia.org/wiki/Gradient_descent
//warning: biharmonic eigenvalues blow up like h^-4 so plain explicit steps explode immediately (issue 20)
void stepLiveNaive(Mesh &m, const std::vector<ShellContact> &contacts, double targetVol, int steps) {
    if (m.vertices.empty() || m.faces.empty()) return;
    const int nv = static_cast<int>(m.vertices.size());
    SurfaceMetric sm = SurfaceMetric::build(m);
    double h2 = sm.totalArea / std::max(1, static_cast<int>(m.faces.size()));
    double bendW = std::max(h2 * 0.25, 1e-6);
    auto A = sm.energy(1.0, bendW);

    Eigen::MatrixXd X(nv, 3);
    for (int i = 0; i < nv; ++i) X.row(i) = m.vertices[i].transpose();

    double step = 0.01;
    for (int s = 0; s < steps; ++s) {
        Eigen::MatrixXd grad = A * X;
        X -= step * grad;
        for (int i = 0; i < nv; ++i) m.vertices[i] = X.row(i).transpose();
        projectVolumeContacts(m, contacts, targetVol, 2);
        for (int i = 0; i < nv; ++i) X.row(i) = m.vertices[i].transpose();
    }
    computeNormals(m);
}

}
