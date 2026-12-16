#include "internal.hpp"
#include "lanes.hpp"
#include "reconstruction/solid_support.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace softvolume::detail {

//fast local surface clip pushing flesh vertices out of penetrating bones during Adaptive poses
int clipSurfaceToBones(Mesh &m, const Region &reg, double pad, const std::vector<SurfaceIndex> *boneBvhs) {
    if (m.vertices.empty() || reg.bones.empty()) return 0;
    struct BoneSurface {
        SurfaceIndex bvh;
        Eigen::AlignedBox3d bounds;
    };
    std::vector<BoneSurface> surfaces;
    if (boneBvhs && boneBvhs->size() == reg.bones.size()) {
        surfaces.reserve(boneBvhs->size());
        for (size_t i = 0; i < boneBvhs->size(); ++i) {
            const auto &bvh = (*boneBvhs)[i];
            if (bvh.empty()) continue;
            Eigen::AlignedBox3d bounds;
            for (const auto &v : reg.bones[i].mesh.vertices) bounds.extend(v);
            bounds.min().array() -= std::max(pad, 0.0);
            bounds.max().array() += std::max(pad, 0.0);
            surfaces.push_back({bvh, bounds});
        }
    } else {
        std::vector<Mesh> supports(reg.bones.size());
        parallelFor(static_cast<int>(reg.bones.size()), [&](int i) {
            supports[i] = solidSupport(reg.bones[i]);
        });
        surfaces.reserve(supports.size());
        for (auto &sol : supports) {
            if (sol.faces.empty()) continue;
            Eigen::AlignedBox3d bounds;
            for (const auto &v : sol.vertices) bounds.extend(v);
            bounds.min().array() -= std::max(pad, 0.0);
            bounds.max().array() += std::max(pad, 0.0);
            surfaces.push_back({SurfaceIndex(sol), bounds});
        }
    }
    if (surfaces.empty()) return 0;

    std::vector<unsigned char> pushedVertex(m.vertices.size(), 0);
    parallelFor(static_cast<int>(m.vertices.size()), [&](int vi) {
        Vec3 &v = m.vertices[vi];
        for (const auto &surface : surfaces) {
            //outside the padded bounds, the bone cannot push this vertex
            if (!surface.bounds.contains(v)) continue;
            ContactHit hit = surface.bvh.queryContact(v);
            double pen = pad - hit.signedDist;
            if (pen > 0.0 && hit.face >= 0) {
                v = hit.pt + pad * hit.normal;
                pushedVertex[vi] = 1;
            }
        }
    });
    int pushed = static_cast<int>(std::count(pushedVertex.begin(), pushedVertex.end(), 1));
    if (pushed > 0) computeNormals(m);
    return pushed;
}

}
