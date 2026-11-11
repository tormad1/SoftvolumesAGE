#include "internal.hpp"
#include "grid_budget.hpp"
#include "reconstruction/solid_support.hpp"

#include <algorithm>
#include <cmath>

namespace softvolume {

bool ReconstructionResult::ok() const {
    for (const auto &d : diagnostics) {
        if (d.error) return false;
    }
    return true;
}

namespace {

//fast path: if a single closed bone already covers all control points and meets volume target just return it
bool useBareBone(const Region &reg, Mesh &out) {
    if (reg.bones.size() != 1 || reg.bones[0].isDot()) return false;
    Mesh sol = detail::solidSupport(reg.bones[0]);
    if (sol.faces.empty()) return false;

    detail::SurfaceIndex bvh(sol);
    double bv = enclosedVolume(sol);
    if (reg.targetVolume > bv + 1e-9) return false;

    //fixed strict < 0 check from before so points right on the bone surface still count as covered
    for (const auto &pt : reg.points) {
        if (bvh.signedDistance(pt.position) > 1e-6) return false;
    }

    out = std::move(sol);
    return true;
}

//build a rough bounding capsule grid around bones and points to seed surface nets
Mesh seedFromGrid(const Region &reg, double cs) {
    Vec3 lo(1e30, 1e30, 1e30);
    Vec3 hi(-1e30, -1e30, -1e30);
    auto grow = [&](const Vec3 &v) { lo = lo.cwiseMin(v); hi = hi.cwiseMax(v); };

    std::vector<detail::SurfaceIndex> boneBvhs;
    for (const auto &bn : reg.bones) {
        for (const auto &v : bn.mesh.vertices) grow(v);
        boneBvhs.emplace_back(bn.isDot() ? Mesh{} : bn.mesh);
    }
    for (const auto &pt : reg.points) grow(pt.position);

    double rad = std::max(cs * 2.0, 0.06);
    double pad = rad + cs * 3.0;
    lo.array() -= pad;
    hi.array() += pad;

    Vec3 szD = ((hi - lo) / cs).array().ceil() + 3.0;
    detail::requireGrid("Region seed", szD, cs);

    Mesh bestMesh;
    //try 4 half cell origin phases so unlucky saddle hits can resolve without refining the grid
    for (int phase = 0; phase < 4; ++phase) {
        detail::Grid g;
        g.cell = cs;
        g.origin = lo + detail::gridPhaseOffset(phase, cs);
        g.size = szD.cast<int>();
        g.values.resize(static_cast<size_t>(g.size.prod()), 1.0);

        for (int z = 0; z < g.size.z(); ++z) {
            for (int y = 0; y < g.size.y(); ++y) {
                for (int x = 0; x < g.size.x(); ++x) {
                    Vec3 p = g.point(x, y, z);
                    double d = 1e30;
                    for (size_t bi = 0; bi < reg.bones.size(); ++bi) {
                        const auto &bn = reg.bones[bi];
                        double bd = bn.isDot() ? (p - bn.mesh.vertices[0]).norm() - rad : boneBvhs[bi].signedDistance(p) - rad;
                        d = std::min(d, bd);
                    }
                    for (const auto &pt : reg.points) d = std::min(d, (p - pt.position).norm() - rad);
                    g.values[g.index(x, y, z)] = d;
                }
            }
        }

        detail::hintExterior(g, reg.facingPoints, cs * 0.75);
        detail::fillInterior(g);
        detail::smoothGrid(g, 1);
        detail::disambiguateGrid(g, 0.0);
        Mesh m = detail::extractSurfaceNets(g, 0.0);
        detail::relaxMesh(m, 3, 0.3);
        if (detail::checkMesh(m).ok) return m;
        if (bestMesh.faces.empty()) bestMesh = std::move(m);
    }
    return bestMesh;
}

//measure how well the fitted shell obeys mesh validity, volume target, pins, and loose point enclosure
ConstraintResiduals measureRegion(const Region &reg, const Mesh &m, std::vector<Diagnostic> &diags) {
    ConstraintResiduals cr;
    detail::SurfaceIndex bvh;
    detail::MeshCheck chk = detail::checkAndIndex(m, bvh);
    cr.meshValid = chk.ok;
    if (!chk.ok) diags.push_back({"invalid_mesh", chk.why, reg.id, 0, true});

    double vol = enclosedVolume(m);
    if (reg.targetVolume > 0.0) cr.volumeError = std::abs(vol - reg.targetVolume) / reg.targetVolume;
    if (cr.volumeError > 0.02) diags.push_back({"volume_mismatch", "fitted volume missed target by more than 2 percent", reg.id, 0, false});

    if (!bvh.empty()) {
        for (const auto &pt : reg.points) {
            double sd = bvh.signedDistance(pt.position);
            if (pt.tightness >= 1.0 - 1e-6) {
                cr.maxPinError = std::max(cr.maxPinError, std::abs(sd));
            } else if (sd > 0.0) {
                cr.maxOutsidePoint = std::max(cr.maxOutsidePoint, sd);
            }
        }
        auto exposed = detail::exposedBonePoints(reg, bvh, 1e-4);
        for (const auto &ep : exposed) cr.maxBoneExposure = std::max(cr.maxBoneExposure, ep.depth);

        //sample along guide links to make sure the shell actually covers bridge spans
        detail::GuideSurface gs(reg);
        for (const auto &seg : gs.links) {
            for (int k = 1; k < 4; ++k) {
                Vec3 sample = seg.first + (0.25 * k) * seg.second;
                double sd = bvh.signedDistance(sample);
                if (sd > 0.0) cr.maxOutsidePoint = std::max(cr.maxOutsidePoint, sd);
            }
        }
    }
    if (cr.maxPinError > 1e-2) diags.push_back({"pin_miss", "hard pin point missed shell surface", reg.id, 0, false});
    if (cr.maxOutsidePoint > 1e-2) diags.push_back({"point_outside", "loose control point sits outside shell", reg.id, 0, false});
    if (cr.maxBoneExposure > 1e-3) diags.push_back({"bone_exposed", "bone vertex pokes outside flesh shell", reg.id, 0, false});
    return cr;
}

//fit one region and refit with extra bone support contacts if bones poke out
RegionResult fitRegion(const Region &reg, const SolverSettings &cfg, std::vector<Diagnostic> &diags) {
    RegionResult rr;
    rr.id = reg.id;
    Mesh m;
    if (useBareBone(reg, m)) {
        rr.volume = enclosedVolume(m);
        rr.residuals = measureRegion(reg, m, diags);
        rr.mesh = std::move(m);
        return rr;
    }

    Mesh seed;
    if (reg.bones.size() == 1 && !reg.bones[0].isDot()) seed = detail::inflateBoneSeed(reg.bones[0], reg.targetVolume, cfg.cellSize);
    if (seed.faces.empty()) seed = seedFromGrid(reg, cfg.cellSize);

    std::vector<Vec3> supportPts;
    ConstraintResiduals cr;
    std::vector<Diagnostic> lastDiags;
    for (int pass = 0; pass < 4; ++pass) {
        lastDiags.clear();
        m = detail::solveVolumeShell(reg, seed, reg.targetVolume, cfg.maxIterations, supportPts);
        cr = measureRegion(reg, m, lastDiags);
        if (cr.maxBoneExposure <= 1e-3) break;

        detail::SurfaceIndex bvh(m);
        auto exposed = detail::exposedBonePoints(reg, bvh, 1e-4);
        if (exposed.empty()) break;

        //sort deepest exposed bone points first, dedupe nearby ones, and cap per pass
        std::sort(exposed.begin(), exposed.end(), [](const detail::ExposedPoint &a, const detail::ExposedPoint &b) { return a.depth > b.depth; });
        double minGap2 = (0.5 * cfg.cellSize) * (0.5 * cfg.cellSize);
        int added = 0;
        for (const auto &ep : exposed) {
            if (added >= 24) break;
            bool dup = false;
            for (const auto &old : supportPts) {
                if ((old - ep.pt).squaredNorm() < minGap2) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                supportPts.push_back(ep.pt);
                added++;
            }
        }
        if (added == 0) break;
    }

    diags.insert(diags.end(), lastDiags.begin(), lastDiags.end());
    rr.volume = enclosedVolume(m);
    rr.residuals = cr;
    rr.mesh = std::move(m);
    return rr;
}

}

ReconstructionResult reconstruct(const ReconstructionRequest &request) {
    ReconstructionResult res;
    res.diagnostics = validate(request);
    if (!res.ok()) return res;

    for (const auto &reg : request.regions) res.regions.push_back(fitRegion(reg, request.settings, res.diagnostics));
    if (res.regions.size() == 1) res.exterior = res.regions[0].mesh;
    return res;
}

}
