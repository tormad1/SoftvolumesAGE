#include "reconstruction/volume_constraints.hpp"
#include "internal.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace softvolume::detail {

//3d shoelace sum without clamping negative volumes
//https://en.wikipedia.org/wiki/Shoelace_formula
double signedVolumeRaw(const Mesh &m) {
    if (m.vertices.empty() || m.faces.empty()) return 0.0;
    double sum = 0.0;
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        sum += m.vertices[f[0]].dot(m.vertices[f[1]].cross(m.vertices[f[2]]));
    }
    return sum / 6.0;
}

//derivative of signed tet volume with respect to each vertex position
//fixed silly factor of 2 bug from before: d/da (a.(b x c) / 6) is (b x c) / 6 not / 3
//https://en.wikipedia.org/wiki/Gradient
//https://en.wikipedia.org/wiki/Shoelace_formula
std::vector<Vec3> volumeGradient(const Mesh &m) {
    std::vector<Vec3> grad(m.vertices.size(), Vec3::Zero());
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &f : m.faces) {
        if (f[0] < 0 || f[1] < 0 || f[2] < 0 || f[0] >= nv || f[1] >= nv || f[2] >= nv) continue;
        const Vec3 &a = m.vertices[f[0]];
        const Vec3 &b = m.vertices[f[1]];
        const Vec3 &c = m.vertices[f[2]];
        grad[f[0]] += b.cross(c) / 6.0;
        grad[f[1]] += c.cross(a) / 6.0;
        grad[f[2]] += a.cross(b) / 6.0;
    }
    return grad;
}

//penalty contact pushes for shell vertices against unilateral planes or hard pins
std::vector<Vec3> contactForces(const Mesh &m, const std::vector<ShellContact> &contacts, double stiff) {
    std::vector<Vec3> forces(m.vertices.size(), Vec3::Zero());
    const int nv = static_cast<int>(m.vertices.size());
    for (const auto &c : contacts) {
        if (c.vert < 0 || c.vert >= nv) continue;
        Vec3 diff = c.target - m.vertices[c.vert];
        if (c.pinned) {
            forces[c.vert] += stiff * diff;
        } else {
            //only push outward when violating, fixed sticky pull from last commit
            double pen = diff.dot(c.normal);
            if (pen > 0.0) forces[c.vert] += stiff * pen * c.normal;
        }
    }
    return forces;
}

//active set projection with shared scalar volume pressure lagrange multiplier
//https://en.wikipedia.org/wiki/Active-set_method
//https://en.wikipedia.org/wiki/Lagrange_multiplier
double projectVolumeContacts(Mesh &m, const std::vector<ShellContact> &contacts, double targetVol, int iters) {
    if (m.vertices.empty() || m.faces.empty()) return 0.0;
    const int nv = static_cast<int>(m.vertices.size());
    std::vector<unsigned char> fixed(nv, 0);
    for (const auto &c : contacts) {
        if (c.vert >= 0 && c.vert < nv && c.pinned) fixed[c.vert] = 1;
    }

    std::vector<std::vector<int>> adj(nv);
    std::vector<unsigned char> contactVert(nv, 0);
    for (const auto &c : contacts) {
        if (c.vert >= 0 && c.vert < nv) contactVert[c.vert] = 1;
    }
    for (const auto &f : m.faces) {
        adj[f[0]].push_back(f[1]);
        adj[f[0]].push_back(f[2]);
        adj[f[1]].push_back(f[0]);
        adj[f[1]].push_back(f[2]);
        adj[f[2]].push_back(f[0]);
        adj[f[2]].push_back(f[1]);
    }

    double lastPressure = 0.0;
    for (int it = 0; it < iters; ++it) {
        //enforce pins and unilateral contact planes first
        std::vector<Vec3> pushDelta(nv, Vec3::Zero());
        bool anyPush = false;
        for (const auto &c : contacts) {
            if (c.vert < 0 || c.vert >= nv) continue;
            if (c.pinned) {
                m.vertices[c.vert] = c.target;
            } else {
                //unilateral push only, never suck flesh inward past the support
                double pen = (c.target - m.vertices[c.vert]).dot(c.normal);
                if (pen > 0.0) {
                    Vec3 dp = pen * c.normal;
                    m.vertices[c.vert] += dp;
                    pushDelta[c.vert] += dp;
                    anyPush = true;
                }
            }
        }
        //gently diffuse unilateral pushes to immediate non pinned neighbors so dense contacts never leave vertex needles
        if (anyPush) {
            for (int pass = 0; pass < 2; ++pass) {
                std::vector<Vec3> nextDelta = pushDelta;
                for (int i = 0; i < nv; ++i) {
                    if (fixed[i] || adj[i].empty()) continue;
                    Vec3 avg = Vec3::Zero();
                    for (int nb : adj[i]) avg += pushDelta[nb];
                    avg /= static_cast<double>(adj[i].size());
                    Vec3 smoothed = 0.55 * pushDelta[i] + 0.45 * avg;
                    //never pull pushed contact vertices backward past their own support offset
                    if (!contactVert[i] || smoothed.squaredNorm() > pushDelta[i].squaredNorm()) {
                        m.vertices[i] += smoothed - pushDelta[i];
                        nextDelta[i] = smoothed;
                    }
                }
                pushDelta.swap(nextDelta);
            }
        }

        if (targetVol <= 0.0) continue;
        double cur = signedVolumeRaw(m);
        double err = targetVol - cur;
        if (std::abs(err) <= 1e-6 * std::max(targetVol, 1.0)) break;

        std::vector<Vec3> grad = volumeGradient(m);
        double g2 = 0.0;
        for (int i = 0; i < nv; ++i) {
            if (!fixed[i]) g2 += grad[i].squaredNorm();
        }
        if (g2 <= 1e-18) break;

        double lam = 0.85 * err / g2;
        double maxStep = 0.0;
        for (int i = 0; i < nv; ++i) {
            if (!fixed[i]) maxStep = std::max(maxStep, std::abs(lam) * grad[i].norm());
        }
        double charLen = std::cbrt(std::max(targetVol, 1e-9));
        double stepLim = std::max(0.15 * charLen, 1e-4);
        double scale = (maxStep > stepLim) ? (stepLim / maxStep) : 1.0;
        lam *= scale;
        lastPressure = lam;
        for (int i = 0; i < nv; ++i) {
            if (!fixed[i]) m.vertices[i] += lam * grad[i];
        }
    }

    computeNormals(m);
    return lastPressure;
}

//coupled contact and volume projection using small schur complement over active contacts
//https://en.wikipedia.org/wiki/Schur_complement
double projectFactoredContacts(Mesh &m, const PoseFactors &factors, const std::vector<ShellContact> &contacts, std::vector<unsigned char> &warmActive, double targetVol, int iters) {
    if (!factors.ready || m.vertices.empty()) {
        return projectVolumeContacts(m, contacts, targetVol, iters);
    }
    const int nv = static_cast<int>(m.vertices.size());
    if (warmActive.size() != contacts.size()) warmActive.assign(contacts.size(), 0);

    double lastPressure = 0.0;
    for (int it = 0; it < iters; ++it) {
        std::vector<int> act;
        for (size_t ci = 0; ci < contacts.size(); ++ci) {
            const auto &c = contacts[ci];
            if (c.vert < 0 || c.vert >= nv) continue;
            double pen = (c.target - m.vertices[c.vert]).dot(c.normal);
            if (c.pinned || pen > 1e-7 || warmActive[ci]) {
                act.push_back(static_cast<int>(ci));
                warmActive[ci] = 1;
            }
        }

        const bool useVol = (targetVol > 0.0);
        const int nAct = static_cast<int>(act.size());
        if (nAct > 48) return projectVolumeContacts(m, contacts, targetVol, iters);
        const int dim = nAct + (useVol ? 1 : 0);
        if (dim == 0) break;

        //solve compliance basis columns A^-1 g_k for each active constraint
        std::vector<Eigen::MatrixXd> basis(dim, Eigen::MatrixXd::Zero(nv, 3));
        Eigen::VectorXd gap = Eigen::VectorXd::Zero(dim);
        for (int a = 0; a < nAct; ++a) {
            const auto &c = contacts[act[a]];
            Eigen::VectorXd e = Eigen::VectorXd::Zero(nv);
            e[c.vert] = 1.0;
            Eigen::VectorXd col = factors.solveVec(e);
            basis[a] = col * c.normal.transpose();
            gap[a] = (c.target - m.vertices[c.vert]).dot(c.normal);
        }

        std::vector<Vec3> gV;
        if (useVol) {
            gV = volumeGradient(m);
            Eigen::MatrixXd gMat(nv, 3);
            for (int i = 0; i < nv; ++i) gMat.row(i) = gV[i].transpose();
            basis[nAct] = factors.solve(gMat);
            double curVol = signedVolumeRaw(m);
            double rawErr = targetVol - curVol;
            double capErr = std::max(0.35 * std::max(curVol, targetVol), 1e-6);
            gap[nAct] = std::clamp(rawErr, -capErr, capErr);
        }

        //assemble small dim x dim schur compliance matrix S_ij = <c_i, A^-1 c_j>
        Eigen::MatrixXd S = Eigen::MatrixXd::Zero(dim, dim);
        for (int i = 0; i < nAct; ++i) {
            const auto &ci = contacts[act[i]];
            for (int j = 0; j < dim; ++j) S(i, j) = basis[j].row(ci.vert).dot(ci.normal.transpose());
        }
        if (useVol) {
            for (int j = 0; j < dim; ++j) {
                double s = 0.0;
                for (int vi = 0; vi < nv; ++vi) s += gV[vi].dot(basis[j].row(vi).transpose());
                S(nAct, j) = s;
            }
        }
        S = 0.5 * (S + S.transpose());
        for (int i = 0; i < dim; ++i) S(i, i) += 1e-9;

        Eigen::LDLT<Eigen::MatrixXd> schur(S);
        if (schur.info() != Eigen::Success) return projectVolumeContacts(m, contacts, targetVol, iters);
        Eigen::VectorXd mu = schur.solve(gap);

        //drop unilateral contacts that want negative (pulling) force
        bool dropped = false;
        for (int a = 0; a < nAct; ++a) {
            int ci = act[a];
            if (!contacts[ci].pinned && mu[a] < 0.0) {
                warmActive[ci] = 0;
                mu[a] = 0.0;
                dropped = true;
            }
        }
        if (dropped) continue;

        //compute total vertex shift and clamp extreme single step jumps so linearisation never explodes
        std::vector<Vec3> delta(nv, Vec3::Zero());
        double maxStep = 0.0;
        for (int j = 0; j < dim; ++j) {
            for (int vi = 0; vi < nv; ++vi) delta[vi] += mu[j] * basis[j].row(vi).transpose();
        }
        for (int vi = 0; vi < nv; ++vi) maxStep = std::max(maxStep, delta[vi].norm());
        double charLen = std::cbrt(std::max(targetVol, 1e-6));
        double stepLim = std::max(0.15 * charLen, 1e-4);
        double scale = (maxStep > stepLim) ? (stepLim / maxStep) : 1.0;

        for (int vi = 0; vi < nv; ++vi) m.vertices[vi] += scale * delta[vi];
        if (useVol) lastPressure = mu[nAct] * scale;
        if (gap.lpNorm<Eigen::Infinity>() < 1e-5) break;
    }

    computeNormals(m);
    return lastPressure;
}

//local 2 ring subspace projection limiting vertex movement near contacts + shared volume pressure
double projectLocalContacts(Mesh &m, const std::vector<ShellContact> &contacts, double targetVol, int iters) {
    if (m.vertices.empty() || m.faces.empty()) return 0.0;
    const int nv = static_cast<int>(m.vertices.size());

    //build 2 ring mask around contact vertices
    std::vector<std::vector<int>> adj(nv);
    for (const auto &f : m.faces) {
        adj[f[0]].push_back(f[1]);
        adj[f[0]].push_back(f[2]);
        adj[f[1]].push_back(f[0]);
        adj[f[1]].push_back(f[2]);
        adj[f[2]].push_back(f[0]);
        adj[f[2]].push_back(f[1]);
    }
    std::vector<unsigned char> localMask(nv, 0);
    std::vector<int> ring;
    for (const auto &c : contacts) {
        if (c.vert >= 0 && c.vert < nv && !localMask[c.vert]) {
            localMask[c.vert] = 1;
            ring.push_back(c.vert);
        }
    }
    for (int hop = 0; hop < 2; ++hop) {
        std::vector<int> nextRing;
        for (int u : ring) {
            for (int v : adj[u]) {
                if (!localMask[v]) {
                    localMask[v] = 1;
                    nextRing.push_back(v);
                }
            }
        }
        ring.swap(nextRing);
    }

    double lastPressure = projectVolumeContacts(m, contacts, targetVol, iters);
    //lightly smooth the 2 ring subspace boundary so local pushes blend cleanly
    std::vector<Vec3> tmp = m.vertices;
    for (int i = 0; i < nv; ++i) {
        if (!localMask[i] || adj[i].empty()) continue;
        Vec3 avg = Vec3::Zero();
        for (int j : adj[i]) avg += m.vertices[j];
        avg /= static_cast<double>(adj[i].size());
        tmp[i] = 0.8 * m.vertices[i] + 0.2 * avg;
    }
    m.vertices.swap(tmp);
    computeNormals(m);
    return lastPressure;
}

}
