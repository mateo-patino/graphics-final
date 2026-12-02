#include "bp_shading.h"
#include "intersect.h"
#include "reflect.h"
#include "Ray.h"
#include "Plane.h"
#include "AABBTree.h"
#include "MeshTriangle.h"
#include "barycentric_coordinates.h"
#include <algorithm>
#include <cmath>


/* Fudge factor for detecting intersections. SHOULD ALWAYS BE A POSITIVE VALUE */
constexpr double EPSILON = 0.0000001;

/* Intensity of the ambient light for all color channels */
constexpr double AMBIENT_INTENSITY = 0.1;


/*
* Returns true if `shadow_ray` intersects with some object in `obejcts`.
*
* `shadow_ray` should be a ray originated at the hit point between a viewing ray and an object
* with direction l, where l is the vector from the surface to the light source.
*
* NOTE: this function could likely be replaced with a call to first_hit(), but first_hit has too much
* bloat for the purposes of shadow detection.
*/
static bool shadow_ray_intersects(const Ray& shadow_ray, const std::vector<std::shared_ptr<Object>>& objects, double max_t) 
{
    const double min_t = EPSILON; 
    double t;

    /* We do not care about the normal vector returned by the intersection solver */
    Eigen::Vector3d ignore_n;

    for (int i = 0, len = objects.size(); i < len; i++) 
    {
        if (objects[i]->obj_type == PLANE) {
            std::shared_ptr<Plane> plane = std::static_pointer_cast<Plane>(objects[i]->obj);
            if (ray_intersect_plane(shadow_ray, *plane, min_t, t, ignore_n)) {
                /* If t is "below" the surface or t is past the light source's position, continue searching */
                if (t < min_t || t > max_t) {
                    continue;
                }
                return true;
            }
        }
        else if (objects[i]->obj_type == AABBTREE) {
            std::shared_ptr<aabb_node> tree = std::static_pointer_cast<aabb_node>(objects[i]->obj);
            std::shared_ptr<aabb_node> descendant;
            if (ray_intersect_aabb(shadow_ray, tree, min_t, max_t, t, descendant, ignore_n)) {
                /* If t is "below" the surface or t is past the light source's position, continue searching */
                if (t < min_t || t > max_t) {
                    continue;
                }
                return true;
            }
        }
    }

    return false;
}


/*
* Initializes a ray to `out`.
* We offset the ray's origin by a small amount so that the intersection
* solvers don't pick it up as a valid solution.
*/
static void get_shadow_ray(const Eigen::Vector3d& hit_point, const Eigen::Vector3d& to_light,
                           const Eigen::Vector3d& normal, Ray& out)
{
    const Eigen::Vector3d offset_from_surface = EPSILON * normal.normalized();

    out.origin = offset_from_surface + hit_point;
    out.direction = to_light.normalized();
}


/*
* Computes the half vector given the viewing ray and the to_light vector from the surface to the light source
* Note that the half-length vector uses the negative of the viewing direction vector.
*/
static Eigen::Vector3d get_half_vector(const Eigen::Vector3d& to_light, const Ray& viewing_ray) 
{
    return (-1*viewing_ray.direction.normalized() + to_light).normalized();
}


/*
* Adds the Lambertian diffusion contribution to the `color` vector
*/
static void lambertian_diffuse(Eigen::Vector3d& color, const Eigen::Vector3d& kd, const Eigen::Vector3d& intensity,
                       const Eigen::Vector3d& normal, const Eigen::Vector3d& to_light) 
{
    const double max_factor = std::max(0.0, normal.dot(to_light));

    /* Element-wise multiplication of the diffuse coefficient and intensity vectors */
    for (int i = 0; i < 3; i++) {
        color[i] += kd[i] * intensity[i] * max_factor;
    }
}


/*
* Add the specular Blinn-Phong component to `color`.
*/
static void blinn_phong_specular(Eigen::Vector3d& color, const Eigen::Vector3d& ks, const Eigen::Vector3d& intensity, 
                const Eigen::Vector3d& normal, const Eigen::Vector3d& half_vector, double phong_exponent) 
{
    const double max_factor = std::pow(std::max(0.0, normal.dot(half_vector)), phong_exponent);

    for (int i = 0; i < 3; i++) {
        color[i] += ks[i] * intensity[i] * max_factor; 
    }
}


/*
* Note the normal vector fed into this function should ALWAYS be of unit length. The current
* pipeline satisfies that now as the intersection solvers for Sphere, Plane, and Triangle return
* unit normal vectors to the surface of intersection.
*
* Nevertheless, we still normalize n for safety (i.e. ensuring I don't lose points!)
*/
Eigen::Vector3d blinn_phong_shading_on_plane(const Ray & ray, std::shared_ptr<Plane> plane, const double & t, const Eigen::Vector3d & n,
        const std::vector<std::shared_ptr<Object>> & objects, const std::vector<std::shared_ptr<Light>> & lights)
{
    /* Extract material properties. Note the coefficients are 3-vectors, one entry per color channel */
    const Eigen::Vector3d ambient_coef = plane->material->ka;
    const Eigen::Vector3d diffuse_coef = plane->material->kd; 
    const Eigen::Vector3d specular_coef = plane->material->ks;

    const double phong_exp = plane->material->phong_exponent;

    const Eigen::Vector3d hit_point = ray.origin + t * ray.direction;

    /* Regardless of any light sources, ambient light always exists */
    Eigen::Vector3d color = AMBIENT_INTENSITY * ambient_coef; 

    /*
    * Iterate over all light sources and add their respective diffuse and specular contributions.
    * If the light source is behind an object, we do not perfom Blinn-Phong shading.
    */
    std::shared_ptr<Light> light;
    Eigen::Vector3d to_light; /* Same as l = the output of the Light::direction method */
    Ray shadow_ray(hit_point, Eigen::Vector3d::Zero());
    double max_t;
    
    const Eigen::Vector3d normal = n.normalized();
    for (int i = 0, len = lights.size(); i < len; i++) 
    {
        light = lights[i];

        light->direction(hit_point, to_light, max_t);

        /* If current light ray is blocked by object, skip this light source */
        get_shadow_ray(hit_point, to_light, normal, shadow_ray);
        if (shadow_ray_intersects(shadow_ray, objects, max_t)) 
        {
            continue;
        }
        
        /* No shadow ray intersections so compute diffuse and specular contributions */
        lambertian_diffuse(color, diffuse_coef, light->I, normal, to_light);
        blinn_phong_specular(color, specular_coef, light->I, normal, get_half_vector(to_light, ray), phong_exp);
    }

    return color;
}


Eigen::Vector3d blinn_phong_shading_on_mesh(const Ray & ray, std::shared_ptr<aabb_node> descendant, const double & t, const Eigen::Vector3d & n,
        const std::vector<std::shared_ptr<Object>> & objects, const std::vector<std::shared_ptr<Light>> & lights)
{
    // Extract the hit triangle and its material.
    std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(descendant);
    const MeshMaterial & material = (*triangle->materials)[triangle->material_id];

    // Compute the hit point and its barycentric coordinates.
    const Eigen::Vector3d hit_point = ray.origin + t * ray.direction;
    const Eigen::Vector3d weights = barycentric_coordinates(hit_point, triangle->V.row(triangle->F(triangle->f,0)), triangle->V.row(triangle->F(triangle->f,1)), triangle->V.row(triangle->F(triangle->f,2)));

    // Interpolate the three per-corner UV coordinates at the hit point.
    Eigen::Vector2d uv = Eigen::Vector2d::Zero();
    if (triangle->TC && triangle->FTC)
    {
        Eigen::Vector2d uv0 = (*triangle->TC).row((*triangle->FTC)(triangle->f,0));
        Eigen::Vector2d uv1 = (*triangle->TC).row((*triangle->FTC)(triangle->f,1));
        Eigen::Vector2d uv2 = (*triangle->TC).row((*triangle->FTC)(triangle->f,2));
        uv = weights(0) * uv0 + weights(1) * uv1 + weights(2) * uv2;
    }

    // Select the diffuse color from the texture or from the material table.
    Eigen::Vector3d diffuse_coef = material.color;
    if (material.has_texture && triangle->textures && material.texture_id >= 0) {
        diffuse_coef = (*triangle->textures)[material.texture_id].sample(uv(0), uv(1));
    }
    const Eigen::Vector3d ambient_coef = diffuse_coef;
    const Eigen::Vector3d specular_coef = material.ks;
    const double phong_exp = material.phong_exponent;

    // Regardless of any light sources, ambient light always exists.
    Eigen::Vector3d color = AMBIENT_INTENSITY * ambient_coef;

    // Iterate over all light sources and add their respective diffuse and specular contributions.
    std::shared_ptr<Light> light;
    Eigen::Vector3d to_light;
    Ray shadow_ray(hit_point, Eigen::Vector3d::Zero());
    double max_t;
    const Eigen::Vector3d normal = n.normalized();
    for (int i = 0, len = lights.size(); i < len; i++)
    {
        light = lights[i];
        light->direction(hit_point, to_light, max_t);

        // If current light ray is blocked by object, skip this light source.
        get_shadow_ray(hit_point, to_light, normal, shadow_ray);
        if (shadow_ray_intersects(shadow_ray, objects, max_t)) continue;

        // No shadow ray intersections so compute diffuse and specular contributions.
        lambertian_diffuse(color, diffuse_coef, light->I, normal, to_light);
        blinn_phong_specular(color, specular_coef, light->I, normal, get_half_vector(to_light, ray), phong_exp);
    }

    return color;
}


