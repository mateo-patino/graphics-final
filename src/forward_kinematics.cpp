#include "forward_kinematics.h"
#include "euler_angles_to_transform.h"
#include <functional> // std::function /* TODO: why are encouraged to use this header? */


static void fk_helper(const Skeleton& sk, int bone_idx, std::vector<Eigen::Affine3d, Eigen::aligned_allocator<Eigen::Affine3d>>& T,
               std::vector<bool>& computed)
{
    /* Exit early if we already computed the transformation for this bone */
    if (computed[bone_idx]) {
        return;
    }

    const Bone& curr_bone = sk[bone_idx];

    /* Eigen::Isometry tells Eigen this transformation is only rotation+translation, so it optimizes a bit */
    const Eigen::Affine3d inv_rest_T = curr_bone.rest_T.inverse(Eigen::Isometry);
    const Eigen::Affine3d rot = euler_angles_to_transform(curr_bone.xzx);

    /* Current bone is the root, so no parent transformation */
    if (curr_bone.parent_index == -1) 
    {
        T[bone_idx] = curr_bone.rest_T * rot * inv_rest_T; 
        computed[bone_idx] = true;
        return;
    } 

    /* Current bone has a parent, so recurse */
    fk_helper(sk, curr_bone.parent_index, T, computed); 

    T[bone_idx] = T[curr_bone.parent_index] * curr_bone.rest_T * rot * inv_rest_T;
    computed[bone_idx] = true;
}


/*
* The purpose of this function is to compute the linear transformation
* from rest position to some pose position for every bone in a skeleton.
*
* A pose is specified by giving each bone a set of 3 Euler angles. Given
* these angles and the canonical-to-rest transformation for each bone,
* we are able to compute the rest-to-pose transformation for each bone.
*
* Ti = Ti[parent] * canonical-to-rest * rot * inv-canonical-to-rest
*/
void forward_kinematics(
  const Skeleton & skeleton, /* typedef for std::vector<Bone> */
  std::vector<Eigen::Affine3d,Eigen::aligned_allocator<Eigen::Affine3d> > & T)
{
    T.resize(skeleton.size(),Eigen::Affine3d::Identity());

    /* Stores true if the deformation for the i-th bone has been computed */
    std::vector<bool> computed(skeleton.size(), false);

    /*
    * We need to iterate and call the recursive helper on each bone as opposed
    * to calling the helper once on some arbitrary bone because otherwise certain 
    * branches of the tree may never be traversed or leaf nodes may be left 
    * unvisited.
    */
    for (int i = 0; i < static_cast<int>(skeleton.size()); i++) 
    {
        fk_helper(skeleton, i, T, computed);
    }

}

