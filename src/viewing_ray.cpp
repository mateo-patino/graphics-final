#include "viewing_ray.h"
#include "Ray.h"

#include <Eigen/Core>


/*
* Computes the scene point vector s that points from the eye point of `camera`
* to the pixel at row `i` and column `j` as measured from the top-left corner of
* the image plane (this is the convention per the README).
*
* NOTE! `width` and `height` refer to the physical dimensions of the image plane in 
* 3-space. They are NOT the same as the width and height parameters of the viewing_ray 
* function, which represent pixel counts!
*/
static Eigen::Vector3d scene_point(const Camera& camera, double width, double height, int npix_w, int npix_h, 
                                   int i, int j) {

    /* Confirm that camera's u, v, w are guaranteed to be unit length in the test suites */
    Eigen::Vector3d up = camera.v;
    Eigen::Vector3d right = camera.u;
    
    /* Center of the image plane */
    Eigen::Vector3d view = -1 * camera.w;
    Eigen::Vector3d center = camera.e + camera.d * view;

    /* Geometric (physical/spatial) top-left corner of the image plane */
    Eigen::Vector3d top_left = center - (width / 2) * right + (height / 2) * up;

    /*
    * To reach pixel (i, j), we add j pixel-widths plus half a pixel-width along the
    * right direction and add i pixel-heights plus half a pixel-height along the down
    * direction. The one-half corrections ensure the ray passes through the geometric 
    * center of each pixel as opposed to the top-left corner.
    */
    const double pix_width = (double)width / npix_w;
    const double pix_height = (double)height / npix_h;

    return top_left + (j * pix_width + pix_width / 2) * right - (i * pix_height + pix_height / 2) * up;
}



Ray viewing_ray(const Camera & camera, const int i, const int j, const int width, const int height) {

    /* Rename the pixel count variables because they're quite confusing */
    int npix_w = width;
    int npix_h = height;

    /* 
    * Set the ray's origin at the camera eye.
    * To make the ray land at the center of pixel (i, j), we need to set the
    * direction to s - e, where s is the scene point vector and e is the eye
    * point.
    */
    Ray out(camera.e, scene_point(camera, camera.width, camera.height, npix_w, npix_h, i, j) - camera.e);

    return out;
}
