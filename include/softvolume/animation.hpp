#pragma once

#include <softvolume/softvolume.hpp>
#include <memory>
#include <string>
#include <vector>

namespace softvolume {

enum class SkinQuality {
    Checked,
    Visual,
};

enum class PoseQuality {
    Full,
    Preview,
    Adaptive,
    Live,
};

enum class PosePass {
    Initial,
    Full,
    Preview,
    Fallback,
    Rigid,
    Adaptive,
    Live,
};

struct PoseResult {
    ReconstructionResult reconstruction;
    PosePass pass = PosePass::Initial;
    bool displayOnly = false;
    std::string fallbackReason;
};

//stateful sequence solver reusing mesh topology and factorizations across moving poses
class PoseSolver {
public:
    explicit PoseSolver(std::vector<Id> independentIds = {});
    ~PoseSolver();
    PoseSolver(PoseSolver &&) noexcept;
    PoseSolver &operator=(PoseSolver &&) noexcept;
    PoseSolver(const PoseSolver &) = delete;
    PoseSolver &operator=(const PoseSolver &) = delete;

    void reset();
    void setLiveStressTolerance(double tol);
    PoseResult solve(const ReconstructionRequest &req, PoseQuality quality = PoseQuality::Full);
    PoseResult solveRegion(const ReconstructionRequest &req, PoseQuality quality = PoseQuality::Full);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

//additional solid such as a muscle that shapes exterior skin without taking flesh volume
struct ExtraSolid {
    Id id = 0;
    Id ownerRegion = 0;
    Mesh mesh;
};

struct SkinRequest {
    std::vector<RegionResult> flesh;
    std::vector<Bone> bones;
    std::vector<ExtraSolid> extraSolids;
    SkinQuality quality = SkinQuality::Checked;
    double cellSize = 0.04;
    double clearance = 0.0;
};

struct SkinResult {
    Mesh skin;
    std::vector<Diagnostic> diagnostics;
    bool ok() const;
};

//wrap exterior skin around flesh shells, closed bones, and extra solids
SkinResult wrapSkin(const SkinRequest &req);

}
