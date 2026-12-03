#include "AABBTree.h"
#include "insert_box_into_box.h"
#include "MeshTriangle.h"

#include <memory>

/*
* Finds the longest dimension of a box. 
* Returns 0, 1, or 2 if x, y, or z is the longest dimension, respectively.
*/
static int get_longest_dimension(const BoundingBox& box) {
    const Eigen::RowVector3d diff = box.max_corner - box.min_corner;
    
    if (diff(0) > diff(1)) {
        return diff(0) > diff(2) ? 0 : 2;
    }
    
    return diff(1) > diff(2) ? 1 : 2;
}


/*
* Sorts `lst` along `axis` and returns index of the pointer to the object in
* the median position of the array. The function only operates on the 
* interval [low, high] of `objects`.
*/
static int get_object_at_median(std::vector<std::shared_ptr<aabb_node>>& lst, int axis, int low, int high) {
    
    /* Sort along desired axis */
    std::sort(lst.begin() + low, lst.begin() + high + 1, 
            [axis](const auto& a, const auto& b) { return a->box.center()(axis) < b->box.center()(axis); });

    return low + (high - low) / 2;
}


static void create_aabb_tree(std::vector<std::shared_ptr<aabb_node>>& lst, aabb_node& node, int low, int high) {
     
    if (low > high) {
        return;
    }

    /* Grow node's box to contain all objects in the list in range [low, high] */
    for (int i = low; i <= high; i++) 
    {
        insert_box_into_box(lst[i]->box, node.box);
    } 

    /* One or two triangles remain in [low, high]. Point node directly to them, recall triangles are ut into a box by default */
    if (low == high) 
    {
        node.left = lst[low];
        node.right = nullptr;
        return;
    }
    else if (high == low + 1)
    {
        node.left = lst[low];
        node.right = lst[high];
        return;
    }

    /* Find longest dimension of the current box */
    const int split_along = get_longest_dimension(node.box);  

    /* 
    * Sort objects along longest axis and get object in the median position.
    * After this call, objects[low, high] will sorted according to `split_along`
    */
    const int median_idx = get_object_at_median(lst, split_along, low, high);
    
    /*
    * Create the left and right child nodes. Calling make_shared ensures these are
    * created on the heap. empty is a hack to make create_aabb_tree return without
    * performing any operations since the constructor for AABBTree (which makes a 
    * a call to create_aabb_tree) will run when make_shared is called.
    */
    const std::vector<std::shared_ptr<aabb_node>> dummy_empty;

    /*
    * Only create a new AABBTree node if two or more elements remain in each half.
    * If only one element remains in a given half, point node's pointer directly to
    * the object (i.e. do not wrap the element inside an AABBTree node).
    */
    if (low == median_idx) {
        node.left = lst[low];
    }
    else 
    {
        auto left_volume = std::make_shared<aabb_node>(dummy_empty);
        create_aabb_tree(lst, *left_volume, low, median_idx);
        node.left = left_volume;
    }

    if (median_idx + 1 == high) {
        node.right = lst[high];
    }
    else 
    {
        std::shared_ptr<aabb_node> right_volume = std::make_shared<aabb_node>(dummy_empty);
        create_aabb_tree(lst, *right_volume, median_idx + 1, high);
        node.right = right_volume;
    }
}

aabb_node::aabb_node(const std::vector<std::shared_ptr<aabb_node>>& triangles) 
{
    /* Make mutable copy of the object pointers so that we can sort it */
    std::vector<std::shared_ptr<aabb_node>> t_cpy = triangles;

    create_aabb_tree(t_cpy, *this, 0, static_cast<int>(t_cpy.size()) - 1);
}

void refit_aabb_tree(const std::shared_ptr<aabb_node> & tree)
{
    // Stop if there is no node to refit.
    if (!tree) return;

    // Refit a leaf triangle from its current vertex positions.
    if (!tree->left && !tree->right)
    {
        std::shared_ptr<MeshTriangle> triangle = std::static_pointer_cast<MeshTriangle>(tree);
        triangle->refit_box();
        return;
    }

    // Refit both child subtrees before refitting this node.
    refit_aabb_tree(tree->left);
    refit_aabb_tree(tree->right);

    // Rebuild this node's box from its current child boxes.
    tree->box = BoundingBox();
    if (tree->left) insert_box_into_box(tree->left->box, tree->box);
    if (tree->right) insert_box_into_box(tree->right->box, tree->box);
}
