#include "raycolor.h"
#include "first_hit.h"
#include "blinn_phong_shading.h"
#include "reflect.h"
#include "Ray.h"

/* Fudge factor for detecting intersections. SHOULD ALWAYS BE A POSITIVE VALUE */
constexpr double EPSILON = 0.0000001;


/* Maximum number of recursive calls */
constexpr int MAX_RECURSIVE_DEPTH = 10;


/*
* This function implements the recursive reflection routine using
* linear/ordinary recursion. I left it here so that I can come back
* and look at it in the future, but it is NOT USED by the actual
* ray tracing pipeline for this assignment.
*/
static Eigen::Vector3d ray_color_good(const Ray& ray, double min_t, const std::vector<std::shared_ptr<Object>>& objects,                        
        const std::vector< std::shared_ptr<Light> > & lights, const int num_recursive_calls)
{
    Eigen::Vector3d color;

    /* Check if current ray intersects at all. If not, return background color */
    int hit_id = 0;
    double t = 0;
    Eigen::Vector3d normal;

    if (!first_hit(ray, min_t, objects, hit_id, t, normal)) {
        color[0] = 0, color[1] = 0; color[2] = 0;
        return color;
    }

    /*
    * Compute local color, and if possible, recurse to collect reflected light and its
    * contribution.
    */
    const Eigen::Vector3d km = objects[hit_id]->material->km;
    color = blinn_phong_shading(ray, hit_id, t, normal, objects, lights);

    if (num_recursive_calls < MAX_RECURSIVE_DEPTH) {

        const Eigen::Vector3d hit_point = ray.origin + t * ray.direction;
        const Eigen::Vector3d r = reflect(ray.direction, normal);
        const Ray reflection_ray = { hit_point, r.normalized() };

        color += km.cwiseProduct(ray_color_good(reflection_ray, EPSILON, objects, lights, num_recursive_calls + 1));
    }

    return color;
}

/*
* This function computes the local color contribution of a surface and makes a 
* recursive call to compute the mirror contribution. Note the rgb parameter
* is being used to pass a reflected_color vector to each recursive call so
* that the caller can figure out what the net reflected color contribution
* (account for that chain of km factor multiplcation is) and multiply
* that contribution by the local km.
*
* See above for a linear recursion implementation which is much more intutive.
*/
bool raycolor(const Ray & ray, const double min_t, const std::vector< std::shared_ptr<Object> > & objects, 
        const std::vector< std::shared_ptr<Light> > & lights, const int num_recursive_calls, Eigen::Vector3d & rgb)
{
 
    /* Check if current ray intersects at all. If not, return background color */
    int hit_id = 0;
    double t = 0;
    Eigen::Vector3d normal;

    if (!first_hit(ray, min_t, objects, hit_id, t, normal)) {
        rgb[0] = 0, rgb[1] = 0, rgb[2] = 0;
        return false;
    }
    normal = normal.normalized();

    /*
    * Compute local color, and if possible, recurse to collect reflected light and its
    * contribution.
    */
    Eigen::Vector3d local_color;
    local_color = blinn_phong_shading(ray, hit_id, t, normal, objects, lights);

    Eigen::Vector3d reflection_color(0, 0, 0);
    if (num_recursive_calls < MAX_RECURSIVE_DEPTH) {

        const Eigen::Vector3d hit_point = ray.origin + t * ray.direction;
        const Eigen::Vector3d r = reflect(ray.direction, normal);
        const Ray reflection_ray = { hit_point + EPSILON * normal, r.normalized() };
        
        raycolor(reflection_ray, EPSILON, objects, lights, num_recursive_calls + 1, reflection_color);
    }

    const Eigen::Vector3d km = objects[hit_id]->material->km;
    rgb = local_color + km.cwiseProduct(reflection_color); 

    return true;
}
