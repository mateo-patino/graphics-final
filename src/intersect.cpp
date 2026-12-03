#include "intersect.h"
#include "MeshTriangle.h"
#include "ray_intersect_triangle.h"
#include <Eigen/Geometry>


/* Tolerance for determining a zero value */
constexpr double EPSILON = 1e-12;


/*
* Returns true if abs(`val`) < EPSILON (i.e. val is zero).
*/
static bool is_zero(double val) {
    return std::abs(val) < EPSILON;
}


enum SIDE {
    LEFT,
    RIGHT
};


enum OBJECT_TYPE {
    PRIMITIVE,
    TREE_NODE
};


static OBJECT_TYPE get_object_type(const std::shared_ptr<aabb_node>& obj) {
    /* If node is a pointer to an AABB tree, the cast succeeds and fails otherwise */
    if (obj->left || obj->right) {
        return TREE_NODE;
    }

    return PRIMITIVE;
}

static Eigen::Vector3d triangle_normal(const std::shared_ptr<MeshTriangle> & triangle)
{
    // Convert the triangle's dynamic matrix rows into fixed-size vectors.
    Eigen::Vector3d A = triangle->V.row(triangle->F(triangle->f,0)).transpose();
    Eigen::Vector3d B = triangle->V.row(triangle->F(triangle->f,1)).transpose();
    Eigen::Vector3d C = triangle->V.row(triangle->F(triangle->f,2)).transpose();

    // Compute and normalize the triangle normal.
    return (B - A).cross(C - A).normalized();
}


static int get_material_priority(const std::shared_ptr<aabb_node>& obj)
{
    std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(obj);
    if (!triangle->materials || triangle->material_id < 0) {
        return 0;
    }

    return (*triangle->materials)[triangle->material_id].priority;
}


/* Ray-Plane intersection test */
bool ray_intersect_plane(const Ray& ray, const Plane& plane, const double min_t, double& t, Eigen::Vector3d& n)
{
    const Eigen::Vector3d eye = ray.origin;
    const Eigen::Vector3d dir = ray.direction;

    /*
    * If the plane's normal is normal to the ray's direction, no unique intersection exists.
    */
    const double denominator = dir.dot(plane.normal);
    if (is_zero(denominator)) {
        return false;
    }

    double t_tmp = (plane.normal.dot(plane.point - eye)) / denominator;
    if (t_tmp < min_t) {
        return false;
    }

    t = t_tmp;
    
    /* Set the `n` output parameter to the plane's normalized normal vector */
    n = plane.normal.normalized();

    return true;
}


/* Ray-AABBTree intersecion test */
bool ray_intersect_aabb(const Ray& ray, const std::shared_ptr<aabb_node> tree, const double min_t, const double max_t, double& t,
                        std::shared_ptr<aabb_node>& descendant, Eigen::Vector3d& normal)
{
    /* Check if ray intersects this tree's box */
    if (!ray_intersect_box(ray, tree->box, min_t, max_t)) {
        return false;
    }

    /* Store two possible sets of hit information in case the ray hits both boxes */
    bool left_hit = false, right_hit = false;
    double t_tmp_left, t_tmp_right;
    std::shared_ptr<aabb_node> desc_left;
    std::shared_ptr<aabb_node> desc_right;
    Eigen::Vector3d normal_left, normal_right;

    /*
    * Below we implement the following logic:
    * 1) If a child is not a primitive, it must be a aabb_node so we recurse. 
    * 2) If it is a primitive, we call the ray intersection method and record
    *    any hits.
    * 3) Repeat this for both children.
    */
    
    /* LEFT CHILD */
    if (tree->left && get_object_type(tree->left) == PRIMITIVE) 
    {
        std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(tree->left);
        if (ray_intersect_triangle(ray,
                                   triangle->V.row(triangle->F(triangle->f,0)),
                                   triangle->V.row(triangle->F(triangle->f,1)),
                                   triangle->V.row(triangle->F(triangle->f,2)),
                                   min_t, max_t, t_tmp_left)) 
        {
            /* Could this incorrectly overwrite desc_left? Intuitively it shouldnt */
            desc_left = tree->left;
            normal_left = triangle_normal(triangle);
            left_hit = true;
        }
    }
    else if (tree->left) 
    {
        left_hit = ray_intersect_aabb(ray, tree->left, min_t, max_t, t_tmp_left, desc_left, normal_left);
    }

    /* RIGHT CHILD */
    if (tree->right && get_object_type(tree->right) == PRIMITIVE) 
    {
        std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(tree->right);
        if (ray_intersect_triangle(ray,
                                   triangle->V.row(triangle->F(triangle->f,0)),
                                   triangle->V.row(triangle->F(triangle->f,1)),
                                   triangle->V.row(triangle->F(triangle->f,2)),
                                   min_t, max_t, t_tmp_right)) 
        {
            desc_right = tree->right;
            normal_right = triangle_normal(triangle);
            right_hit = true;
        }
    }
    else if (tree->right) 
    {
        right_hit = ray_intersect_aabb(ray, tree->right, min_t, max_t, t_tmp_right, desc_right, normal_right);
    }

    /* Choose which side's hit to return if both of them hit */
    SIDE select_side;
    if (left_hit && !right_hit) {
        select_side = LEFT;
    }
    else if (!left_hit && right_hit) {
        select_side = RIGHT;
    }
    else if (left_hit && right_hit) {
        if (t_tmp_left < t_tmp_right - EPSILON) {
            select_side = LEFT;
        }
        else if (t_tmp_right < t_tmp_left - EPSILON) {
            select_side = RIGHT;
        }
        else {
            const int left_priority = get_material_priority(desc_left);
            const int right_priority = get_material_priority(desc_right);
            select_side = left_priority > right_priority ? LEFT : RIGHT;
        }
    }
    else {
        return false;
    }

    /* Write hit information of the side with the closest hit */
    if (select_side == LEFT) {
        t = t_tmp_left;
        descendant = desc_left;
        normal = normal_left;
    }
    else {
        t = t_tmp_right;
        descendant = desc_right;
        normal = normal_right;
    }

    return true;
}
