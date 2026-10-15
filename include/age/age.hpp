#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

namespace age {

using Vec3 = Eigen::Vector3d;
using Face = Eigen::Vector3i;
using Id = int;

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<Face> faces;
    std::vector<Vec3> normals;
};

//flesh point placed around a bone
struct ControlPoint {
    Id id = 0;
    Vec3 position = Vec3::Zero();
    double tightness = 0.0; //0 = loose, 1 = pinned to surface
    bool guide = false;
};

//unified bone support: either a single dot (1 vertex, no faces) or a closed mesh
//got tired of duplicating everything for DotBone vs MeshBone
struct Bone {
    Id id = 0;
    Mesh mesh;
    Id driver = 0;

    bool isDot() const { return mesh.faces.empty() && mesh.vertices.size() == 1; }
};

//temp anchor idea: just remember nearest bone vertex id
//todo: probably jumps around a lot on coarse bone meshes
struct VertexAnchor {
    Id bone = 0;
    int vertex = -1;
};

double enclosedVolume(const Mesh &mesh);
VertexAnchor attachVertexAnchor(const Bone &bone, const Vec3 &point);
Vec3 evaluateVertexAnchor(const Bone &bone, const VertexAnchor &anchor);

}
