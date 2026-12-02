#ifndef TEXTURE_H
#define TEXTURE_H

#include "MeshMaterial.h"
#include <Eigen/Core>
#include <string>
#include <vector>

struct Texture
{
  int width;
  int height;
  std::vector<unsigned char> rgb;

  Eigen::Vector3d sample(double u, double v) const;
};

bool load_diffuse_textures(const std::string & texture_dir, std::vector<MeshMaterial> & materials, std::vector<Texture> & textures);

#endif
