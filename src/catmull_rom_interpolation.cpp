#include "catmull_rom_interpolation.h"
#include <Eigen/Dense>


/*
* Performs a vanilla binary search on the list of keyframes.
*
* It returns a non-negative integer if the index of the numerically exact t
* is found. Otherwise, the search returns the index where the queried time
* would be inserted as a negative number. The caller can negate this number
* and subtract one from it to retrieve the true index where the queried t would go. 
*/

static int binary_search_kf(const std::vector<std::pair<double, Eigen::Vector3d>>& kf, double qt, int low, int high)
{
    /* Return index where qt would go in the list in order */
    if (high < low) {
        return -low - 1;
    }

    int mid = low + (high - low) / 2;

    /* Numerically unlikely but I possible nonetheless */
    if (kf[mid].first == qt) {
        return mid;
    }
    else if (kf[mid].first > qt) 
    {
        return binary_search_kf(kf, qt, low, mid - 1);
    }
    else {
        return binary_search_kf(kf, qt, mid + 1, high);
    }
}


Eigen::Vector3d catmull_rom_interpolation(
  const std::vector<std::pair<double, Eigen::Vector3d> > & keyframes,
  double t)
{ 
    /* If a bone doesn't have a keyframe vector, it means it doesn't rotate relative to its parent,
    * so its xzx angle vector should be zero */
    if (keyframes.empty()) {
        return Eigen::Vector3d::Zero();
    }

    /* Find the pairs i, j that contain the query time */
    int idx = binary_search_kf(keyframes, t, 0, keyframes.size() - 1);
    if (idx >= 0) {
        return keyframes[idx].second;
    }

    /* idx is now the index where t would go if it were inserted in the list */ 
    idx = -1*idx - 1;

    /* Query time is before earliest keyframe available */
    if (idx == 0) {
        return keyframes[0].second;
    }
    /* Query time is after latest keyframe available */
    else if (idx == static_cast<int>(keyframes.size())) {
        return keyframes.back().second;
    }

    /* 
    * If t should go in index idx, then t(idx-1) < t < t(idx), so
    * these are the left and right keyframes we'll use for interpolation
    */
    int i = idx - 1;
    int j = idx;

    auto get_slope = [](const std::vector<std::pair<double, Eigen::Vector3d>>& kf, int i) -> Eigen::Vector3d
    {
        if (i - 1 < 0) {
            /* Forward difference */
            return (kf[i+1].second - kf[i].second) / (kf[i+1].first - kf[i].first);
        }
        else if (static_cast<std::size_t>(i + 1) >= kf.size()) {
            /* Backward difference */
            return (kf[i].second - kf[i-1].second) / (kf[i].first - kf[i-1].first);
        }

        /* Central difference */
        return (kf[i+1].second - kf[i-1].second) / (kf[i+1].first - kf[i-1].first);
    };

    const Eigen::Vector3d slope_i = get_slope(keyframes, i);
    const Eigen::Vector3d slope_j = get_slope(keyframes, j);

    /* h is the time difference and u is parameter we'll use in many places */
    const double h = keyframes[j].first - keyframes[i].first;
    const double u = (t - keyframes[i].first) / h;

    /* To evaluate the spline curve, we must compute 3 terms and add them */
    const Eigen::Vector3d first_term = (2*u*u*u - 3*u*u + 1) * keyframes[i].second;
    const Eigen::Vector3d second_term = (u*u*u - 2*u*u + u) * h * slope_i;
    const Eigen::Vector3d third_term = (-2*u*u*u + 3*u*u) * keyframes[j].second;
    const Eigen::Vector3d fourth_term = (u*u*u - u*u) * h * slope_j;

    return first_term + second_term + third_term + fourth_term;
}
