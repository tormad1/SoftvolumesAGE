#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <utility>
#include <vector>

namespace softvolume {

using Vec3 = Eigen::Vector3d;
using Face = Eigen::Vector3i;
using Id = int;

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<Face> faces;
    std::vector<Vec3> normals;
};

//control point placed around bone support to shape the flesh shell
struct ControlPoint {
    Id id = 0;
    Vec3 position = Vec3::Zero();
    double tightness = 0.0; //0 = loose, 1 = pinned to shell boundary
    bool guide = false;
};

//unified bone support: either a single dot bone (1 vertex, no faces) or a closed mesh bone
struct Bone {
    Id id = 0;
    Mesh mesh;
    Id driver = 0;

    bool isDot() const { return mesh.faces.empty() && mesh.vertices.size() == 1; }
};

//attachment onto a bone face using barycentric weights (face == -1 for dot bones)
//https://en.wikipedia.org/wiki/Barycentric_coordinate_system
struct BoneAnchor {
    Id bone = 0;
    int face = -1;
    Vec3 barycentric = Vec3(1.0, 0.0, 0.0);
};

//one flesh region around one or more bones
struct Region {
    Id id = 0;
    std::vector<Bone> bones;
    std::vector<ControlPoint> points;
    std::vector<std::pair<Id, Id>> guides;
    std::vector<Vec3> facingPoints;
    double targetVolume = 0.0;
    bool modular = false;
};

struct RegionConnection {
    Id first = 0;
    Id second = 0;
    double radius = 0.05;
};

struct PointCoupling {
    Id first = 0;
    Id second = 0;
};

enum class StressReference {
    Surface,
    Displacement,
};

struct VolumeLock {
    double transport = 0.0;
    bool implicitFlow = false;
};

struct SolverSettings {
    double cellSize = 0.05;
    int maxIterations = 64;
    int settleIterations = 0;
    VolumeLock volume;
    StressReference stressReference = StressReference::Surface;
    bool useControlSpread = true;
};

struct ReconstructionRequest {
    std::vector<Region> regions;
    std::vector<RegionConnection> joins;
    std::vector<PointCoupling> couplings;
    SolverSettings settings;
};

struct Diagnostic {
    std::string code;
    std::string message;
    Id regionId = 0;
    Id itemId = 0;
    bool error = true;
};

enum class FitRetry {
    None,
    ClosePins,
    FinerGrid,
};

struct FitWork {
    int passes = 0;
    int retries = 0;
    FitRetry lastRetry = FitRetry::None;
};

struct ConstraintResiduals {
    double volumeError = 0.0;
    double maxPinError = 0.0;
    double maxOutsidePoint = 0.0;
    double maxBoneExposure = 0.0;
    bool meshValid = false;
};

struct RegionResult {
    Id id = 0;
    Mesh mesh;
    double volume = 0.0;
    ConstraintResiduals residuals;
    FitWork work;
};

struct ReconstructionResult {
    std::vector<RegionResult> regions;
    Mesh exterior;
    std::vector<Diagnostic> diagnostics;
    bool ok() const;
};

struct SettlingResult {
    Mesh mesh;
    ConstraintResiduals residuals;
    int iterationsRun = 0;
    bool converged = false;
};

double enclosedVolume(const Mesh &mesh);
BoneAnchor attachBoneAnchor(const Bone &bone, const Vec3 &point);
Vec3 evaluateBoneAnchor(const Bone &bone, const BoneAnchor &anchor);
std::vector<Diagnostic> validate(const ReconstructionRequest &request);
ReconstructionResult reconstruct(const ReconstructionRequest &request);
SettlingResult resumeFit(const Region &reg, const Mesh &startMesh, const SolverSettings &settings);

}
