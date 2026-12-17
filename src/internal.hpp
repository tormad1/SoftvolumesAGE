#pragma once

#include "softvolume/softvolume.hpp"
#include <algorithm>
#include <memory>
#include <string>

namespace softvolume::detail {

struct MeshCheck {
    bool ok = true;
    std::string why;
};

//lightweight runtime pose state replacing old TopologyStudy debug scaffolding
struct PoseContext {
    bool reuseTopology = false;
    bool displayOnly = false;
    double liveStressTol = 0.05;
};

struct ClosestHit {
    int face = -1;
    Vec3 bary = Vec3(1.0, 0.0, 0.0);
    Vec3 pt = Vec3::Zero();
    double dist = 0.0;
};

struct ContactHit {
    int face = -1;
    Vec3 bary = Vec3(1.0, 0.0, 0.0);
    Vec3 pt = Vec3::Zero();
    Vec3 normal = Vec3(0.0, 1.0, 0.0);
    double signedDist = 0.0;
    bool inside = false;
};

//bvh over a triangle mesh so we stop doing O(N) scans everywhere
class SurfaceIndex {
public:
    SurfaceIndex() = default;
    explicit SurfaceIndex(const Mesh &m);

    bool empty() const;
    bool sameTopology(const Mesh &m) const;
    bool refit(const Mesh &m);
    ClosestHit query(const Vec3 &p) const;
    ClosestHit queryWithHint(const Vec3 &p, int hintFace) const;
    ContactHit queryContact(const Vec3 &p) const;
    bool inside(const Vec3 &p) const;
    bool insideByWinding(const Vec3 &p) const;
    bool intersectsSelf() const;
    bool withinFace(const Vec3 &a, const Vec3 &b, const Vec3 &c, double tol) const;
    double unsignedDistance(const Vec3 &p) const;
    double signedDistance(const Vec3 &p) const;

private:
    struct Data;
    std::shared_ptr<Data> impl;
};

//lightweight per vertex closest face hint cache across moving frames
struct ContactSearch {
    std::vector<int> hints;

    ClosestHit query(const SurfaceIndex &bvh, int slot, const Vec3 &p) {
        if (slot < 0) return bvh.query(p);
        if (slot >= static_cast<int>(hints.size())) hints.resize(static_cast<size_t>(slot) + 1, -1);
        ClosestHit hit = bvh.queryWithHint(p, hints[slot]);
        hints[slot] = hit.face;
        return hit;
    }
};

struct Grid {
    Vec3 origin = Vec3::Zero();
    double cell = 0.05;
    Eigen::Vector3i size = Eigen::Vector3i::Zero();
    std::vector<double> values;

    int index(int x, int y, int z) const { return x + size.x() * (y + size.y() * z); }
    Vec3 point(int x, int y, int z) const { return origin + cell * Vec3(x, y, z); }
};

//recompute per-vertex normals from triangle faces
void computeNormals(Mesh &mesh);

//barycentric weights (u,v,w) moved to triangle_projection.hpp
//check closed 2-manifold + winding + self-intersections
MeshCheck checkMesh(const Mesh &m);
MeshCheck checkAndIndex(const Mesh &m, SurfaceIndex &out);
bool incidentIntersects(const Mesh &m, const std::vector<int> &verts);

//small thread local cache so wrapSkin reuses fresh verified flesh BVHs without rebuilding them
void rememberPose(const Mesh &m, const SurfaceIndex &bvh);
bool verifiedPose(const Mesh &m, SurfaceIndex &out);

//flood fill from outer boundary so sealed air pockets inside become negative too
void fillInterior(Grid &grid);

//find bone points poking outside the fitted flesh shell
struct ExposedPoint {
    Vec3 pt = Vec3::Zero();
    double depth = 0.0;
};
std::vector<ExposedPoint> exposedBonePoints(const Region &reg, const SurfaceIndex &shellBvh, double tol);

//combined support geometry (dot bones, mesh bones, and guide link segments)
inline double pointSegmentDist(const Vec3 &p, const Vec3 &a, const Vec3 &b) {
    Vec3 ab = b - a;
    double len2 = ab.squaredNorm();
    double t = len2 > 1e-18 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
    return (p - (a + t * ab)).norm();
}

struct GuideSurface {
    std::vector<Vec3> dots;
    std::vector<SurfaceIndex> meshes;
    std::vector<std::pair<Id, Id>> guideIds;
    std::vector<std::pair<Vec3, Vec3>> links;

    explicit GuideSurface(const Region &reg);
    bool sync(const Region &reg);
    Vec3 closest(const Vec3 &p) const;
};

struct SeamSegment {
    Vec3 anchor = Vec3::Zero();
    Vec3 site = Vec3::Zero();
};

//per voxel nearest bone ownership recorded during assembly sampling so unjoined branches can be cut cleanly
struct BranchSamples {
    std::vector<int> owner;
    std::vector<double> secondGap;
};

struct BranchPatch {
    int boneA = -1;
    int boneB = -1;
    std::vector<int> voxels;
};

std::vector<BranchPatch> findBranchPatches(const Grid &g, const BranchSamples &bs);
void separateBranches(Grid &g, const BranchSamples &bs, const std::vector<SeamSegment> &seams, double cs);
void seedControlSpans(Grid &g, const Region &reg, double cs);

//sample a multi bone coupled assembly onto a voxel grid tracking per bone distances and seam segments
std::vector<Vec3> freeControls(const Region &reg, double tol);
Grid sampleAssembly(const Region &reg, const std::vector<SeamSegment> &seams, double cs, int phase = 0, BranchSamples *branches = nullptr);

//isosurface extraction via marching tetrahedra
Mesh extract(const Grid &grid, double iso = 0.0);

//dual surface nets extraction (cleaner quad topology than marching tets)
Vec3 gridPhaseOffset(int phase, double cs);
void hintExterior(Grid &g, const std::vector<Vec3> &facing, double rad);
void smoothGrid(Grid &g, int passes = 1);
void disambiguateGrid(Grid &g, double iso = 0.0);
Mesh extractSurfaceNets(const Grid &g, double iso = 0.0);
void relaxMesh(Mesh &m, int iters = 4, double lambda = 0.35);
void matchVolume(Mesh &m, double targetVol, int iters = 12);
Mesh extractDotCentered(const Vec3 &center, double rad, double cs);
int eulerCharacteristic(const Mesh &m);

//fast validation for an already bound animated pose skipping static topology checks
std::vector<Diagnostic> validateBoundPose(const ReconstructionRequest &req, const ReconstructionRequest &prev);

//deform a seed shell around bones and control points while keeping target volume
bool hasClosePins(const Region &reg, double minGap);
int clipSurfaceToBones(Mesh &m, const Region &reg, double pad, const std::vector<SurfaceIndex> *boneBvhs = nullptr);
Mesh inflateBoneSeed(const Bone &bn, double targetVol, double cs);
Mesh solveVolumeShell(const Region &reg, const Mesh &seed, double targetVol, int maxIters, const std::vector<Vec3> &supportPts = {}, bool reduceNearbyPins = false, double minPinGap = 0.0, VolumeLock volLock = {}, StressReference stressRef = StressReference::Surface);

}
