#include "reconstruction/live_flesh.hpp"
#include "internal.hpp"

#include <algorithm>
#include <cmath>

namespace softvolume::detail {

//build cotangent + biharmonic metric and conservative diagonal preconditioner
//https://en.wikipedia.org/wiki/Preconditioner
//https://en.wikipedia.org/wiki/Gershgorin_circle_theorem
void LiveMetric::build(const Mesh &m, double bendScale, double targetVol) {
    (void)targetVol;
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

    dirtyVerts.assign(nv, 0);
    vertFaces.assign(nv, {});
    for (int fi = 0; fi < static_cast<int>(m.faces.size()); ++fi) {
        const Face &f = m.faces[fi];
        vertFaces[f[0]].push_back(fi);
        vertFaces[f[1]].push_back(fi);
        vertFaces[f[2]].push_back(fi);
    }
}

void LiveMetric::begin() {
    std::fill(dirtyVerts.begin(), dirtyVerts.end(), 0);
}

void LiveMetric::markDirty(int v) {
    if (v >= 0 && v < static_cast<int>(dirtyVerts.size())) dirtyVerts[v] = 1;
}

//incrementally update lumped mass and local diagonal bound only on faces touching dirty vertices
void LiveMetric::assemble(const Mesh &m) {
    const int nv = static_cast<int>(m.vertices.size());
    if (nv == 0 || dirtyVerts.size() != static_cast<size_t>(nv)) return;
    bool any = false;
    for (unsigned char d : dirtyVerts) {
        if (d) { any = true; break; }
    }
    if (!any) return;

    for (int i = 0; i < nv; ++i) {
        if (!dirtyVerts[i]) continue;
        double areaSum = 0.0;
        for (int fi : vertFaces[i]) {
            const Face &f = m.faces[fi];
            areaSum += 0.5 * (m.vertices[f[1]] - m.vertices[f[0]]).cross(m.vertices[f[2]] - m.vertices[f[0]]).norm();
        }
        sm.mass[i] = std::max(areaSum / 3.0, 1e-12);
    }
}

void LiveMetric::finish() {
    const int nv = static_cast<int>(sm.mass.size());
    if (nv == 0) return;
    Eigen::SparseMatrix<double> absL = sm.L.cwiseAbs();
    Eigen::VectorXd ones = Eigen::VectorXd::Ones(nv);
    Eigen::VectorXd l1 = absL * ones;
    Eigen::VectorXd b1 = absL * (sm.mass.cwiseInverse().cwiseProduct(l1));
    for (int i = 0; i < nv; ++i) {
        if (i < static_cast<int>(dirtyVerts.size()) && dirtyVerts[i]) {
            invDiag[i] = 1.0 / std::max(l1[i] + bendW * b1[i], 1e-9);
        }
    }
}

Eigen::MatrixXd LiveMetric::gradient(const Eigen::MatrixXd &X) const {
    if (X.rows() == 0) return X;
    Eigen::MatrixXd lx = sm.L * X;
    Eigen::MatrixXd ml = sm.mass.cwiseInverse().asDiagonal() * lx;
    return lx + bendW * (sm.L * ml);
}

void LiveStress::bind(const Mesh &restMesh) {
    edges.clear();
    restEdgeLen.clear();
    active.assign(restMesh.vertices.size(), 1);
    activity.assign(restMesh.vertices.size(), 1.0);
    for (const auto &f : restMesh.faces) {
        for (int k = 0; k < 3; ++k) {
            int a = f[k];
            int b = f[(k + 1) % 3];
            if (a < b) {
                edges.emplace_back(a, b);
                restEdgeLen.push_back(std::max((restMesh.vertices[a] - restMesh.vertices[b]).norm(), 1e-9));
            }
        }
    }
}

int LiveStress::evaluate(const Mesh &curMesh) {
    const int nv = static_cast<int>(curMesh.vertices.size());
    if (active.size() != static_cast<size_t>(nv)) active.assign(nv, 1);
    if (activity.size() != static_cast<size_t>(nv)) activity.assign(nv, 1.0);
    if (tolerance <= 0.0) {
        std::fill(active.begin(), active.end(), 1);
        std::fill(activity.begin(), activity.end(), 1.0);
        return nv;
    }
    std::fill(active.begin(), active.end(), 0);
    std::fill(activity.begin(), activity.end(), 0.0);
    double loTol = 0.4 * tolerance;
    double span = std::max(1.0 * tolerance, 1e-6);
    for (size_t e = 0; e < edges.size(); ++e) {
        int a = edges[e].first;
        int b = edges[e].second;
        double curLen = (curMesh.vertices[a] - curMesh.vertices[b]).norm();
        double strain = std::abs(curLen - restEdgeLen[e]) / restEdgeLen[e];
        //smoothly ramp activity instead of binary threshold switching across frames
        if (strain > loTol) {
            double w = std::clamp((strain - loTol) / span, 0.0, 1.0);
            active[a] = 1;
            active[b] = 1;
            activity[a] = std::max(activity[a], w);
            activity[b] = std::max(activity[b], w);
        }
    }
    int cnt = 0;
    for (unsigned char v : active) {
        if (v) cnt++;
    }
    return cnt;
}

//nesterov accelerated preconditioned steps with directional restart when gradient opposes velocity
//https://en.wikipedia.org/wiki/Stochastic_gradient_descent#Momentum
void advanceLive(Mesh &m, const LiveMetric &lm, const std::vector<ShellContact> &contacts, double targetVol, int steps, LiveState *state, const LiveStress *stress) {
    if (m.vertices.empty() || m.faces.empty() || lm.invDiag.size() != static_cast<Eigen::Index>(m.vertices.size())) return;
    const int nv = static_cast<int>(m.vertices.size());

    std::vector<unsigned char> fixed(nv, 0);
    for (const auto &c : contacts) {
        if (c.vert >= 0 && c.vert < nv && c.pinned) fixed[c.vert] = 1;
    }

    LiveState localState;
    LiveState &st = state ? *state : localState;
    //always start each carried frame with zero nesterov velocity so stale momentum never ping pongs frames
    st.reset(nv);

    Eigen::MatrixXd X(nv, 3);
    for (int i = 0; i < nv; ++i) X.row(i) = m.vertices[i].transpose();

    for (int s = 0; s < steps; ++s) {
        double nextT = 0.5 * (1.0 + std::sqrt(1.0 + 4.0 * st.t * st.t));
        double beta = std::clamp((st.t - 1.0) / nextT, 0.0, 0.85);
        st.t = nextT;

        Eigen::MatrixXd Y = X + beta * st.vel;
        Eigen::MatrixXd grad = lm.gradient(Y);

        //adaptive directional restart if momentum pushes uphill against the gradient
        double align = (grad.array() * st.vel.array()).sum();
        if (align > 0.0) {
            st.reset(nv);
            Y = X;
            grad = lm.gradient(Y);
        }

        Eigen::MatrixXd nextX = Y;
        for (int i = 0; i < nv; ++i) {
            double actW = (!stress || stress->activity.size() != static_cast<size_t>(nv)) ? 1.0 : stress->activity[i];
            if (!fixed[i] && actW > 0.0) nextX.row(i) -= (0.75 * actW * lm.invDiag[i]) * grad.row(i);
        }

        //apply contacts
        for (const auto &c : contacts) {
            if (c.vert < 0 || c.vert >= nv) continue;
            Vec3 cur = nextX.row(c.vert).transpose();
            if (c.pinned) {
                nextX.row(c.vert) = c.target.transpose();
            } else {
                double pen = (c.target - cur).dot(c.normal);
                if (pen > 0.0) nextX.row(c.vert) = (cur + pen * c.normal).transpose();
            }
        }

        for (int i = 0; i < nv; ++i) m.vertices[i] = nextX.row(i).transpose();

        //project scalar volume pressure through the preconditioned metric D^-1 gV
        if (targetVol > 0.0) {
            double err = targetVol - signedVolumeRaw(m);
            if (std::abs(err) > 1e-6 * std::max(targetVol, 1.0)) {
                auto gV = volumeGradient(m);
                double denom = 0.0;
                for (int i = 0; i < nv; ++i) {
                    if (!fixed[i]) denom += lm.invDiag[i] * gV[i].squaredNorm();
                }
                if (denom > 1e-18) {
                    double lam = 0.8 * err / denom;
                    for (int i = 0; i < nv; ++i) {
                        if (!fixed[i]) {
                            m.vertices[i] += (lam * lm.invDiag[i]) * gV[i];
                            nextX.row(i) = m.vertices[i].transpose();
                        }
                    }
                }
            }
        }

        st.vel = nextX - X;
        X = nextX;
    }
    computeNormals(m);
}

//detect triangles whose normal flipped past 90 degrees vs reference normal and relax their vertices back out
int unfold(Mesh &m, const std::vector<Vec3> &refNormals, std::vector<int> &repaired) {
    repaired.clear();
    const int nv = static_cast<int>(m.vertices.size());
    if (nv == 0 || m.faces.empty()) return 0;

    std::vector<unsigned char> flippedVert(nv, 0);
    int flippedFaces = 0;
    for (const auto &f : m.faces) {
        Vec3 fn = (m.vertices[f[1]] - m.vertices[f[0]]).cross(m.vertices[f[2]] - m.vertices[f[0]]);
        Vec3 rn = (refNormals.size() == static_cast<size_t>(nv)) ? Vec3(refNormals[f[0]] + refNormals[f[1]] + refNormals[f[2]]) : Vec3::Zero();
        if (fn.squaredNorm() <= 1e-20 || (rn.squaredNorm() > 1e-12 && fn.dot(rn) < 0.0)) {
            flippedVert[f[0]] = 1;
            flippedVert[f[1]] = 1;
            flippedVert[f[2]] = 1;
            flippedFaces++;
        }
    }
    if (flippedFaces == 0) return 0;

    std::vector<std::vector<int>> adj(nv);
    for (const auto &f : m.faces) {
        adj[f[0]].push_back(f[1]);
        adj[f[0]].push_back(f[2]);
        adj[f[1]].push_back(f[0]);
        adj[f[1]].push_back(f[2]);
        adj[f[2]].push_back(f[0]);
        adj[f[2]].push_back(f[1]);
    }

    for (int i = 0; i < nv; ++i) {
        if (flippedVert[i]) repaired.push_back(i);
    }

    std::vector<Vec3> next = m.vertices;
    for (int pass = 0; pass < 3; ++pass) {
        for (int vi : repaired) {
            if (adj[vi].empty()) continue;
            Vec3 avg = Vec3::Zero();
            for (int nb : adj[vi]) avg += m.vertices[nb];
            avg /= static_cast<double>(adj[vi].size());
            next[vi] = 0.5 * m.vertices[vi] + 0.5 * avg;
        }
        m.vertices = next;
    }
    computeNormals(m);
    return flippedFaces;
}

bool finishSurface(Mesh &m, const std::vector<Vec3> &refNormals, LiveState *state) {
    std::vector<int> repaired;
    int fixes = unfold(m, refNormals, repaired);
    //only clear momentum on repaired vertices instead of stalling the whole mesh
    if (fixes > 0 && state && state->vel.rows() == static_cast<Eigen::Index>(m.vertices.size())) {
        for (int vi : repaired) state->vel.row(vi).setZero();
    }
    if (repaired.empty()) return true;
    return !incidentIntersects(m, repaired);
}

}
