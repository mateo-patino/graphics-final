#ifndef READ_JSON_H
#define READ_JSON_H

#include <vector>
#include <string>
#include <memory>
#include <unordered_map>
#include "Camera.h"
#include "Object.h"
#include "MeshMaterial.h"
// Forward declaration
struct Object;
class Light;

// Read a scene description from a .json file
//
// Input:
//   filename  path to .json file
// Output:
//   camera  camera looking at the scene
//   objects  list of shared pointers to objects
//   lights  list of shared pointers to lights
inline bool read_json(
  const std::string & filename, 
  Camera & camera,
  std::vector<std::shared_ptr<Object> > & objects,
  std::vector<std::shared_ptr<Light> > & lights,
  std::vector<MeshMaterial> & mesh_materials,
  MeshMaterial & default_mesh_material);

// Implementation

#include <json.hpp>
#include "readSTL.h"
#include "dirname.h"
#include "Object.h"
#include "Plane.h"
#include "Light.h"
#include "PointLight.h"
#include "DirectionalLight.h"
#include "Material.h"
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <cassert>

inline bool read_json(
  const std::string & filename, 
  Camera & camera,
  std::vector<std::shared_ptr<Object> > & objects,
  std::vector<std::shared_ptr<Light> > & lights,
  std::vector<MeshMaterial> & mesh_materials,
  MeshMaterial & default_mesh_material)
{
  // Heavily borrowing from
  // https://github.com/yig/graphics101-raycasting/blob/master/parser.cpp
  using json = nlohmann::json;

  std::ifstream infile( filename );
  if( !infile ) return false;
  json j;
  infile >> j;


  // parse a vector
  auto parse_Vector3d = [](const json & j) -> Eigen::Vector3d
  {
    return Eigen::Vector3d(j[0],j[1],j[2]);
  };
  // parse camera
  auto parse_camera = 
    [&parse_Vector3d](const json & j, Camera & camera)
  {
    assert(j["type"] == "perspective" && "Only handling perspective cameras");
    camera.d = j["focal_length"].get<double>();
    camera.e =  parse_Vector3d(j["eye"]);
    camera.v =  parse_Vector3d(j["up"]).normalized();
    camera.w = -parse_Vector3d(j["look"]).normalized();
    camera.u = camera.v.cross(camera.w);
    camera.height = j["height"].get<double>();
    camera.width = j["width"].get<double>();
  };
  parse_camera(j["camera"],camera);

  // Parse materials
  std::unordered_map<std::string,std::shared_ptr<Material> > materials;
  auto parse_materials = [&parse_Vector3d](
    const json & j,
    std::unordered_map<std::string,std::shared_ptr<Material> > & materials)
  {
    materials.clear();
    for(const json & jmat : j)
    {
      std::string name = jmat["name"];
      std::shared_ptr<Material> material(new Material());
      material->ka = parse_Vector3d(jmat["ka"]);
      material->kd = parse_Vector3d(jmat["kd"]);
      material->ks = parse_Vector3d(jmat["ks"]);
      material->km = parse_Vector3d(jmat["km"]);
      material->phong_exponent = jmat["phong_exponent"];
      materials[name] = material;
    }
  };
  parse_materials(j["materials"],materials);

  auto parse_lights = [&parse_Vector3d](
    const json & j,
    std::vector<std::shared_ptr<Light> > & lights)
  {
    lights.clear();
    for(const json & jlight : j)
    {
      if(jlight["type"] == "directional")
      {
        std::shared_ptr<DirectionalLight> light(new DirectionalLight());
        light->d = parse_Vector3d(jlight["direction"]).normalized();
        light->I = parse_Vector3d(jlight["color"]);
        lights.push_back(light);
      }else if(jlight["type"] == "point")
      {
        std::shared_ptr<PointLight> light(new PointLight());
        light->p = parse_Vector3d(jlight["position"]);
        light->I = parse_Vector3d(jlight["color"]);
        lights.push_back(light);
      }
    }
  };
  parse_lights(j["lights"],lights);

  // Parse the default material used by character materials.
  const json & jcharacter = j["character"];
  const json & jdefault = jcharacter["default_material"];
  default_mesh_material.id = -1;
  default_mesh_material.name = "default";
  default_mesh_material.texture = "";
  default_mesh_material.has_texture = false;
  default_mesh_material.texture_id = -1;
  default_mesh_material.color = Eigen::Vector3d(0.05, 0.05, 0.05);
  default_mesh_material.has_color = false;
  default_mesh_material.skip = false;
  default_mesh_material.priority = 0;
  default_mesh_material.ks = parse_Vector3d(jdefault["ks"]);
  default_mesh_material.km = parse_Vector3d(jdefault["km"]);
  default_mesh_material.phong_exponent = jdefault["phong_exponent"];

  // Parse the character material table indexed by face_material.
  const json & jmaterials = jcharacter["materials"];
  mesh_materials.resize(15);
  for (json::const_iterator it = jmaterials.begin(); it != jmaterials.end(); ++it) {
    MeshMaterial material;
    material.id = std::stoi(it.key());
    material.name = (*it)["name"];
    material.texture = "";
    material.has_texture = false;
    material.texture_id = -1;
    // Use a dark neutral color when a material has no texture or explicit color.
    material.color = Eigen::Vector3d(0.05, 0.05, 0.05);
    material.has_color = false;
    material.skip = false;
    material.priority = 0;
    material.ks = default_mesh_material.ks;
    material.km = default_mesh_material.km;
    material.phong_exponent = default_mesh_material.phong_exponent;
    if ((*it).count("texture")) {
      material.texture = (*it)["texture"];
      material.has_texture = true;
    }
    if ((*it).count("color")) {
      material.color = parse_Vector3d((*it)["color"]);
      material.has_color = true;
    }
    if ((*it).count("skip")) material.skip = (*it)["skip"];
    if ((*it).count("priority")) material.priority = (*it)["priority"];
    if (!(*it).count("priority") && (material.name.find("upperweb") != std::string::npos || material.name.find("lowerweb") != std::string::npos)) {
      material.priority = 1;
    }
    if ((*it).count("ks")) material.ks = parse_Vector3d((*it)["ks"]);
    if ((*it).count("km")) material.km = parse_Vector3d((*it)["km"]);
    if ((*it).count("phong_exponent")) material.phong_exponent = (*it)["phong_exponent"];
    mesh_materials[material.id] = material;
  }

  /* Object parsing happens here */
  auto parse_objects = [&parse_Vector3d,&materials](
    const json & j,
    std::vector<std::shared_ptr<Object> > & objects)
  {
    objects.clear();
    for(const json & jobj : j)
    {
        /* Parse a plane. Other object types were here but I got rid of them */
      bool found_plane = false;
      if(jobj["type"] == "plane")
      {
        std::shared_ptr<Plane> plane(new Plane());
        plane->point = parse_Vector3d(jobj["point"]);
        plane->normal = parse_Vector3d(jobj["normal"]).normalized();

        /* Wrap Plane inside my custom Object struct */
        std::shared_ptr<Object> plane_obj = std::make_shared<Object>();
        plane_obj->obj_type = PLANE;
        plane_obj->obj = plane;

        objects.push_back(plane_obj);
        found_plane = true;
      }

      //objects.back()->material = default_material;
      if(jobj.count("material"))
      {
        if(materials.count(jobj["material"]))
        {
            if (found_plane) {
                std::shared_ptr<Plane> pl = std::static_pointer_cast<Plane>(objects.back()->obj);
                pl->material = materials[jobj["material"]];
            }
        }
      }
    }
  };
  parse_objects(j["objects"],objects);

  return true;
}

#endif 
