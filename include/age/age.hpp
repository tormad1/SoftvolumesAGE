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

//attachment onto a bone face using barycentric weights (face == -1 for dot bones)
//https://en.wikipedia.org/wiki/Barycentric_coordinate_system
struct BoneAnchor {
    Id bone = 0;
    int face = -1;
    Vec3 barycentric = Vec3(1.0, 0.0, 0.0);
};

double enclosedVolume(const Mesh &mesh);
BoneAnchor attachBoneAnchor(const Bone &bone, const Vec3 &point);
Vec3 evaluateBoneAnchor(const Bone &bone, const BoneAnchor &anchor);

}
