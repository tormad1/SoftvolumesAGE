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
    std::vector<unsigned char> dirtyVerts;
    std::vector<std::vector<int>> vertFaces;

    void build(const Mesh &m, double bendScale = 0.25, double targetVol = 0.0);
    void begin();
    void markDirty(int v);
    void assemble(const Mesh &m);
    void finish();
    Eigen::MatrixXd gradient(const Eigen::MatrixXd &X) const;
};

struct LiveState {
    Eigen::MatrixXd vel;
    double t = 1.0;

    void reset(int nv) {
        vel = Eigen::MatrixXd::Zero(nv, 3);
        t = 1.0;
    }
};

struct LiveStress {
    std::vector<double> restEdgeLen;
    std::vector<std::pair<int, int>> edges;
    std::vector<unsigned char> active;
    std::vector<double> activity;
    double tolerance = 0.05;

    void bind(const Mesh &restMesh);
    int evaluate(const Mesh &curMesh);
};

//preconditioned live relaxation with nesterov momentum and directional restart
void advanceLive(Mesh &m, const LiveMetric &lm, const std::vector<ShellContact> &contacts, double targetVol, int steps, LiveState *state = nullptr, const LiveStress *stress = nullptr);

//local turnover repair for flipped triangles on tight bends + incident self intersection check
int unfold(Mesh &m, const std::vector<Vec3> &refNormals, std::vector<int> &repaired);
bool finishSurface(Mesh &m, const std::vector<Vec3> &refNormals, LiveState *state = nullptr);

}
