#pragma once

#include "reconstruction/surface_metric.hpp"
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>

namespace softvolume::detail {

//implicit screened poisson diffusion (M + tau * L) p = M * src to localize volume pressure transfer
//https://en.wikipedia.org/wiki/Screened_Poisson_equation
struct SurfaceFlow {
    using SpMat = Eigen::SparseMatrix<double>;
    Eigen::SimplicialLDLT<SpMat> ldlt;
    Eigen::VectorXd mass;
    bool ready = false;

    bool init(const SurfaceMetric &sm, double tau) {
        ready = false;
        const int nv = static_cast<int>(sm.mass.size());
        if (nv == 0 || tau <= 0.0) return false;
        mass = sm.mass;
        SpMat A = tau * sm.L;
        for (int i = 0; i < nv; ++i) A.coeffRef(i, i) += std::max(sm.mass[i], 1e-12);
        A.makeCompressed();
        ldlt.compute(A);
        ready = (ldlt.info() == Eigen::Success);
        return ready;
    }

    Eigen::VectorXd diffuse(const Eigen::VectorXd &src) const {
        if (!ready) return src;
        Eigen::VectorXd rhs = mass.cwiseProduct(src);
        return ldlt.solve(rhs);
    }
};

}
