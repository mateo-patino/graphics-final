#ifndef MESH_MATERIAL_H
#define MESH_MATERIAL_H

#include <Eigen/Core>
#include <string>

struct MeshMaterial
{
  int id;
  std::string name;
  std::string texture;
  bool has_texture;
  int texture_id;
  Eigen::Vector3d color;
  bool has_color;
  bool skip;
  int priority;
  Eigen::Vector3d ks;
  Eigen::Vector3d km;
  double phong_exponent;
};

#endif
