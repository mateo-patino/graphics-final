#include "raycolor.h"
#include "intersect.h"
#include "bp_shading.h"
#include "reflect.h"
#include "Ray.h"
#include "Plane.h"
#include "AABBTree.h"
#include "MeshTriangle.h"

#include <limits>
#include <algorithm>
#include <iostream>
#include <cmath>

/* Fudge factor for detecting intersections. SHOULD ALWAYS BE A POSITIVE VALUE */
constexpr double EPSILON = 0.0000001;


/* Maximum number of recursive calls */
constexpr int MAX_RECURSIVE_DEPTH = 3;


double linear_to_srgb(double c)
{
    // Clamp the linear color value to the displayable range.
    c = std::max(0.0, std::min(c, 1.0));

    // Convert low linear values using the linear part of the sRGB curve.
    if (c <= 0.0031308) {
        return 12.92 * c;
    }

    // Convert the remaining linear values using the nonlinear sRGB curve.
    return 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
}


Eigen::Vector3d raycolor(const Ray & ray, const double min_t, const std::vector< std::shared_ptr<Object> > & objects, 
        const std::vector< std::shared_ptr<Light> > & lights, const int num_recursive_calls)
{
    /* Check if current ray intersects at all. If not, return background color */
    double t = std::numeric_limits<double>::infinity();
    Eigen::Vector3d normal;
    int best_priority = 0;

    /* For saving partial hit information */
    Eigen::Vector3d normal_tmp;
    double t_tmp;
    std::shared_ptr<aabb_node> descendant; // only used if ray hits a tree descendant

    /* Iterate over all objects, recording the first/closest hit. If no hit, return background color (0, 0, 0)  */
    int hit_id = -1;

    for (int i = 0; i < static_cast<int>(objects.size()); i++) 
    {
        bool got_hit = false;
        auto object = objects[i];
        int hit_priority = 0;

        if (object->obj_type == PLANE) {
            auto ptr = std::static_pointer_cast<Plane>(object->obj);
            got_hit = ray_intersect_plane(ray, *ptr, min_t, t_tmp, normal_tmp); 
        }
        else if (object->obj_type == AABBTREE)
        {
            auto ptr = std::static_pointer_cast<aabb_node>(object->obj);
            got_hit = ray_intersect_aabb(ray, ptr, min_t, std::numeric_limits<double>::infinity(), t_tmp, descendant, normal_tmp);
            if (got_hit && descendant) {
                std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(descendant);
                if (triangle->materials && triangle->material_id >= 0) {
                    hit_priority = (*triangle->materials)[triangle->material_id].priority;
                }
            }
        }
        
        /* Update hit information */
        if (got_hit && t_tmp > min_t && (t_tmp < t - EPSILON || (std::abs(t_tmp - t) <= EPSILON && hit_priority > best_priority))) 
        {
            t = t_tmp;
            normal = normal_tmp;
            hit_id = i;
            best_priority = hit_priority;
        }
    }

    if (hit_id == -1) {
        return Eigen::Vector3d(0, 0, 0);
    }
        
    /* We got a hit, so continue recursively collecting color */
    normal = normal.normalized();

    /* Compute local color and extract material */
    auto target = objects[hit_id];
    Eigen::Vector3d local_color;
    Eigen::Vector3d km;

    if (target->obj_type == PLANE){
        auto ptr = std::static_pointer_cast<Plane>(target->obj);
        local_color = blinn_phong_shading_on_plane(ray, ptr, t, normal, objects, lights);
        km = ptr->material->km;
    }
    else {
        local_color = blinn_phong_shading_on_mesh(ray, descendant, t, normal, objects, lights);
        std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(descendant);
        km = (*triangle->materials)[triangle->material_id].km;
    }

    /* Collect reflected color if possible */
    Eigen::Vector3d reflection_color(0, 0, 0);
    if (num_recursive_calls < MAX_RECURSIVE_DEPTH) {

        const Eigen::Vector3d hit_point = ray.origin + t * ray.direction;
        const Eigen::Vector3d r = reflect(ray.direction, normal);
        const Ray reflection_ray = { hit_point + EPSILON * normal, r.normalized() };

        reflection_color = raycolor(reflection_ray, EPSILON, objects, lights, num_recursive_calls + 1);
    }

    return local_color + km.cwiseProduct(reflection_color); 
}
