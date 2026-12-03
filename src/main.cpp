#include <iostream>
#include <vector>
#include <Eigen/Core>
#include <memory>
#include <algorithm>
#include <cstdlib>

#include "read_model_and_rig_from_json.h" 
#include "Camera.h"
#include "read_json.h"
#include "catmull_rom_interpolation.h"
#include "forward_kinematics.h"
#include "linear_blend_skinning.h"
#include "Object.h"
#include "Light.h"
#include "MeshTriangle.h"
#include "AABBTree.h"
#include "raycolor.h"
#include "Texture.h"
#include "viewing_ray.h"
#include "write_ppm.h"

int main(int argc, char **argv)
{
    if (argc != 5) 
    {
        std::cerr << "Usage: ./spiderman <duration> <width> <height> <nproc>\n"; 
        return EXIT_FAILURE;
    }

    /* Video settings (fps, duration, etc.) */
    const unsigned total_duration = static_cast<unsigned>(std::stoul(argv[1])); // seconds 
    const unsigned fps = 30;
    const unsigned num_frames = total_duration * fps; 

    /* Resolution */
    const unsigned width = static_cast<unsigned>(std::stoul(argv[2]));
    const unsigned height = static_cast<unsigned>(std::stoul(argv[3]));

    /* Time stepping */
    const double dt = static_cast<double>(total_duration) / num_frames;
    double t = 0;

    /* Output path */
    namespace fs = std::filesystem;
    const std::string label = "testx";
    std::string output_dir = "renders/" + label + "/";

    if (fs::exists(output_dir)){
        output_dir += get_timestamp() + "/";
    }

    fs::create_directories(output_dir);

    /* Load mesh from the JSON file */
    const std::string mesh_json_path = "./assets/spiderman0.json"; 
    Eigen::MatrixXd V, W;
    Eigen::MatrixXi F;
    Eigen::MatrixXd TC;
    Eigen::MatrixXi FTC;
    Eigen::VectorXi face_material;
    Eigen::VectorXi b;
    std::vector<std::vector<std::pair<double, Eigen::Vector3d>>> fk_anim;
    Skeleton sk;

    if (!read_model_and_rig_from_json(mesh_json_path, V, F, TC, FTC, face_material, sk, W, fk_anim, b))
    {
        std::cerr << "Error: could not read " << mesh_json_path << "\n";
        return EXIT_FAILURE;
    }

    Eigen::MatrixXd deformed_V = V;
    std::vector<Eigen::Affine3d, Eigen::aligned_allocator<Eigen::Affine3d>> T;

    /* Load scene and camera settings from json file */
    const std::string scene_json_path = "./assets/scene.json";
    Camera camera;
    std::vector<std::shared_ptr<Object>> objects;
    std::vector<std::shared_ptr<Light>> lights;
    std::vector<MeshMaterial> mesh_materials;
    MeshMaterial default_mesh_material;
    std::vector<Texture> textures;

    if (!read_json(scene_json_path, camera, objects, lights, mesh_materials, default_mesh_material))
    {
        std::cerr << "Error: could not read " << scene_json_path << "\n";
        return EXIT_FAILURE;
    }


    // Load the diffuse texture images used by the character materials.
    const std::string textures_path = "./assets/textures";
    if (!load_diffuse_textures(textures_path, mesh_materials, textures))
    {
        std::cerr << "Error: could not read " << textures_path << "\n";
        return EXIT_FAILURE;
    }

    /* 
    * Triangle vector. This is the input for the BVH constructor.
    * Note this vector is only built once. Underneath the hood, forward kinematics
    * will modify the V and F matrices that MeshTriangle stores (as references).
    * Note that each MeshTriangle itself does not change throughout the animation.
    */
    std::vector<std::shared_ptr<aabb_node>> triangles;
    triangles.reserve(F.rows());

    for (int f = 0; f < F.rows(); f++) {
        triangles.emplace_back(std::make_shared<MeshTriangle>(deformed_V, F, TC, FTC, face_material, mesh_materials, textures, f));
    }

    // Build the BVH once from the initial mesh positions.
    std::shared_ptr<aabb_node> root = std::make_shared<aabb_node>(triangles);

    // Wrap the tree in our Object struct and push it into the scene once.
    auto tree_obj = std::make_shared<Object>();
    tree_obj->obj_type = AABBTREE;
    tree_obj->obj = root;
    objects.push_back(tree_obj);

    /* Pixel buffer */ 
    std::vector<unsigned char> frame(3*width*height);

    for (unsigned nf = 0; nf < num_frames; nf++) 
    {
        std::cout << "\nProcessing frame " << nf << " out of " << num_frames << "\n";

        /* Compute mesh at time t. Find xzx for all bones, compute new T, and then deform mesh */
        std::cout << "Animation...\n";
        for (int b = 0; b < static_cast<int>(sk.size()); b++) {
            sk[b].xzx = catmull_rom_interpolation(fk_anim[b], t);
        }

        forward_kinematics(sk, T);
        linear_blend_skinning(V, sk, T, W, deformed_V);

        // Refit the existing BVH around the newly posed vertex positions.
        refit_aabb_tree(root);

        /* Render frame with ray tracing layer */
        std::cout << "Rendering...\n";
        for (unsigned i = 0; i < height; i++)
        {
            for (unsigned j = 0; j < width; j++)
            {
                Ray ray = viewing_ray(camera, i, j, width, height);
                
                const Eigen::Vector3d rgb = raycolor(ray, 1.0, objects, lights, 0);

                frame[0+3*(j+width*i)] = static_cast<unsigned char>(std::round(255.0*linear_to_srgb(rgb(0))));
                frame[1+3*(j+width*i)] = static_cast<unsigned char>(std::round(255.0*linear_to_srgb(rgb(1))));
                frame[2+3*(j+width*i)] = static_cast<unsigned char>(std::round(255.0*linear_to_srgb(rgb(2))));
            }
        }
        
        const std::string path = output_dir + "frame_" + std::to_string(nf+1) + ".ppm";
        
        if (!write_ppm(path, frame, width, height)) {
            std::cerr << "Error: failed to write frame " << nf << " to " << path << "\n";
            return EXIT_FAILURE;
        }

        std::cout << "Successfully saved frame " << nf << " to " << path << "\n";
        t += dt;
    }

    return EXIT_SUCCESS;
}
