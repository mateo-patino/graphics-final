#include <iostream>
#include <vector>
#include <Eigen/Core>

#include "read_model_and_rig_from_json.h" 
#include "catmull_rom_interpolation.h"
#include "forward_kinematics.h"
#include "linear_blend_skinning.h"


int main(int argc, char **argv)
{
    /*
    
    For every (t, frame) requested:
        
        compute the Gollum mesh at time t

        put it into a BVH

        feed mesh and scene info into ray tracer

        render and save a single frame

    */

    /* Video settings (fps, duration, etc.) */
    const int total_duration = 30; // seconds 
    const int fps = 60;
    const int num_frames = total_duration * fps; 

    /* Resolution */
    const int width = 1920;
    const int height = 1080;

    /* Time stepping */
    const double dt = static_cast<double>(total_duration) / num_frames;
    double t = 0;

    /* Load mesh from the JSON file */
    const std::string json_filename = "./assets/spiderman0.json"; 
    Eigen::MatrixXd V, W;
    Eigen::MatrixXi F;
    Eigen::VectorXi b;
    std::vector<std::vector<std::pair<double, Eigen::Vector3d>>> fk_anim;
    Skeleton sk;

    read_model_and_rig_from_json(json_filename, V, F, sk, W, fk_anim, b);

    Eigen::MatrixXd deformed_V;
    std::vector<Eigen::Affine3d, Eigen::aligned_allocator<Eigen::Affine3d>> T;

    /* Pixel buffer */ 
    std::vector<unsigned char> frame(3*width*height);

    for (int i = 0; i < num_frames; i++) 
    {
        /* Compute mesh at time t. Find xzx for all bones, compute new T, and then deform mesh */
        for (int b = 0; b < sk.size(); b++) {
            sk[b].xzx = catmull_rom_interpolation(fk_anim[b], t); 
        }

        forward_kinematics(sk, T);
        linear_blend_skinning(V, sk, T, W, deformed_V);
        
        
       
        t += dt;
    }



    return 0;
}
