#include "ray_intersect_box.h"
#include <iostream>
#include <cmath>

/* Fudge factor recommended in the ray tracing assignment */
constexpr double EPSILON = 1e-6;

// Intersect a ray with a **_solid_** box (careful: if the ray or `min_t` lands
// _inside_ the box this could still hit something stored inside the box, so
// this counts as a hit).
//
// Inputs:
//   ray  ray to consider
//   box  Axis-aligned solid box (presumably bounding some thing(s)
//   min_t  minimum parameteric distance along ray to consider for hits
//   max_t  maximum parameteric distance along ray to consider for hits
// Returns true if ray intersects the box between min_t and max_t
bool ray_intersect_box(
  const Ray & ray,
  const BoundingBox& box,
  const double min_t,
  const double max_t)
{
    /*
    * To compute each t value, we first compute the reciprocal of the ray's directional
    * component. This helps us exploit IEEE754 conventions for floating-point division by
    * zero. If the directional component is zero, IEEE754 guaranetees we will get positive
    * or negative infinity. The intervals constructed from these infinities naturally produce
    * the correct intersections for the t-values, so no special handling is required.
    *
    * There is one edge case that does require specific handling, and that is when the ray's
    * directional component is zero and the ray's eye point coordinate is EXACTLY equal to 
    * one or more coordinates of the box's corners. This produces +- inf * 0, which equals
    * NaN in IEEE754. We solve this by checking if any of the directional components are zero,
    * and if so, we check directly whether the ray passes throught the correct interval. If it
    * it doesn't, we can return immediately since this ray will not intersect. If it does,
    * we skip the computation of the t values since we know the ray is in the box along this
    * coordinate axis. By skipping the computation of the t values, we avoid the possibility of
    * doing +-inf * 0 and getting a NaN. 
    *
    * In this function, we use EPSILON in favor of occassionally signaling an intersection when
    * perhaps there is none. This should be the safest thing to do because if no collision truly
    * occurs, the children bounding volumes will return no intersection when evaluated and no harm
    * is done. In the contrary, if we are too aggressive in rejecting intersections, we could miss
    * a real intersection with an object and that is undesirable. Hence, EPSILON here relaxes the
    * strict inequalities in favor of a higher rate of false positives.
    */

    double t_xmin, t_xmax, t_ymin, t_ymax, t_zmin, t_zmax;

    /* Unpack box corner coordinates */
    double xmin = box.min_corner(0), ymin = box.min_corner(1), zmin = box.min_corner(2);
    double xmax = box.max_corner(0), ymax = box.max_corner(1), zmax = box.max_corner(2);
    
    /* Unpack ray's origin and direction coordinates */
    double xe = ray.origin(0), ye = ray.origin(1), ze = ray.origin(2);
    double xd = ray.direction(0), yd = ray.direction(1), zd = ray.direction(2);

    /* These track the lower and upper bounds of the intersection interval of t across the 3 axes */
    double intersection_low;
    double intersection_high;

    /* X-AXIS */
    double x_reciprocal = 1 / xd;
    if (std::isinf(x_reciprocal)) 
    {
        /* xd is exact zero or small enough that the division overflows to infinity, so assume direction's x-component is zero */
        if (xe < xmin - EPSILON || xe > xmax + EPSILON) {
            return false;        
        }

        /* This axis doesn't set any restrictions on the overlap interval, so set t_xmin and t_xmax to min_t and max_t */
        t_xmin = min_t;
        t_xmax = max_t;
    }
    else if (x_reciprocal >= 0) 
    {
        t_xmin = x_reciprocal * (xmin - xe);
        t_xmax = x_reciprocal * (xmax - xe);
    }
    else 
    {
        /* We flip xmax and xmin because here the ray travels in toward negative x values, so it would cross xmax first */
        t_xmin = x_reciprocal * (xmax - xe);
        t_xmax = x_reciprocal * (xmin - xe);
    }

    /* Could this be the wrong initialization? */
    intersection_low = t_xmin;
    intersection_high = t_xmax;

    /* Y-AXIS */
    double y_reciprocal = 1 / yd;
    if (std::isinf(y_reciprocal)) 
    {
        if (ye < ymin - EPSILON || ye > ymax + EPSILON) {
            return false;        
        }
        t_ymin = min_t;
        t_ymax = max_t;
    }
    else if (y_reciprocal >= 0) 
    {
        t_ymin = y_reciprocal * (ymin - ye);
        t_ymax = y_reciprocal * (ymax - ye);
    }
    else 
    {
        t_ymin = y_reciprocal * (ymax - ye);
        t_ymax = y_reciprocal * (ymin - ye);
    }

    intersection_low = std::max(t_ymin, intersection_low);
    intersection_high = std::min(t_ymax, intersection_high);
    
    /* Z-AXIS */
    double z_reciprocal = 1 / zd;
    if (std::isinf(z_reciprocal)) 
    {
        if (ze < zmin - EPSILON || ze > zmax + EPSILON) {
            return false;        
        }
        t_zmin = min_t;
        t_zmax = max_t;
    }
    else if (z_reciprocal >= 0) 
    {
        t_zmin = z_reciprocal * (zmin - ze);
        t_zmax = z_reciprocal * (zmax - ze);
    }
    else 
    {
        t_zmin = z_reciprocal * (zmax - ze);
        t_zmax = z_reciprocal * (zmin - ze);
    }

    intersection_low = std::max(t_zmin, intersection_low);
    intersection_high = std::min(t_zmax, intersection_high);

    /*
    * [intersection_low, intersection_high] represents the interval of t values
    * where the overlap occurs. We reject if these bounds are more than EPSILON
    * away from min_t and max_t.
    */
    return !(intersection_low > intersection_high || intersection_high < min_t - EPSILON || intersection_low > max_t + EPSILON);
}
