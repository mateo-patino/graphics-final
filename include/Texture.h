#ifndef TEXTURE_H
#define TEXTURE_H

#include "MeshMaterial.h"
#include <string>
#include <vector>

struct Texture
{
  int width;
  int height;
  std::vector<unsigned char> rgb;
};

bool load_diffuse_textures(const std::string & texture_dir, std::vector<MeshMaterial> & materials, std::vector<Texture> & textures);

#endif
