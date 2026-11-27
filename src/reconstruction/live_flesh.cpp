#include "reconstruction/live_flesh.hpp"
#include "internal.hpp"

#include <algorithm>
#include <cmath>

namespace softvolume::detail {

//build cotangent + biharmonic metric and conservative diagonal preconditioner
//https://en.wikipedia.org/wiki/Preconditioner
//https://en.wikipedia.org/wiki/Gershgorin_circle_theorem
void LiveMetric::build(const Mesh &m, double bendScale) {
    sm = SurfaceMetric::build(m);
    const int nv = static_cast<int>(m.vertices.size());
    invDiag = Eigen::VectorXd::Ones(nv);
    if (nv == 0 || m.faces.empty()) return;

    double h2 = sm.totalArea / std::max(1, static_cast<int>(m.faces.size()));
    bendW = std::max(h2 * bendScale, 1e-6);

    //row sum of |L| upper bounds largest eigenvalue of L; applying twice bounds L M^-1 L
    Eigen::SparseMatrix<double> absL = sm.L.cwiseAbs();
    Eigen::VectorXd ones = Eigen::VectorXd::Ones(nv);
    Eigen::VectorXd l1 = absL * ones;
    Eigen::VectorXd invM = sm.mass.cwiseInverse();
    Eigen::VectorXd b1 = absL * (invM.cwiseProduct(l1));

    for (int i = 0; i < nv; ++i) {
        double bound = std::max(l1[i] + bendW * b1[i], 1e-9);
        invDiag[i] = 1.0 / bound;
    }
}

Eigen::MatrixXd LiveMetric::gradient(const Eigen::MatrixXd &X) const {
    if (X.rows() == 0) return X;
    Eigen::MatrixXd lx = sm.L * X;
    Eigen::MatrixXd ml = sm.mass.cwiseInverse().asDiagonal() * lx;
    return lx + bendW * (sm.L * ml);
}

}
