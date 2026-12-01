#include "AABBTree.h"
#include "insert_box_into_box.h"
#include "Object.h"
#include <algorithm>
#include <vector>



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
* Sorts `objects` along `axis` and returns index of the pointer to the object in
* the median position of the array. The function only operates on the 
* interval [low, high] of `objects`.
*/
static int get_object_at_median(std::vector<std::shared_ptr<Object>>& objects, int axis, int low, int high) {
    
    /* Sort along desired axis */
    std::sort(objects.begin() + low, objects.begin() + high + 1, 
            [axis](const auto& a, const auto& b) { return a->box.center()(axis) < b->box.center()(axis); });

    return low + (high - low) / 2;
}

/*
* This is a helper to the AABBTree constructor. It performs the recursive logic.
*/
static void create_aabb_tree(std::vector<std::shared_ptr<Object>>& objects, AABBTree& node, int low, int high, int a_depth) 
{
    /* For an empty list, low = 0, high = objects.size() - 1 = -1 */
    node.num_leaves = high - low + 1;
    if (low > high) {
        return;
    }

    /* Grow node's box to contain all objects in the list in range [low, high] */
    for (int i = low; i <= high; i++) 
    {
        if (objects[i]) {
            insert_box_into_box(objects[i]->box, node.box);
        }
    }

    /* Exactly one or two elements remains in the range [low, high] so point the node directly to them */
    if (low == high) {
        node.left = objects[low];
        node.right = nullptr;
        return;
    }
    else if (high == low + 1) {
        node.left = objects[low];
        node.right = objects[high];
        return;
    }

    /* Find longest dimension of the current box */
    int split_along = get_longest_dimension(node.box);  
    
    /* 
    * Sort objects along longest axis and get object in the median position.
    * After this call, objects[low, high] will sorted according to `split_along`
    */
    const int median_idx = get_object_at_median(objects, split_along, low, high);
    
    /*
    * Create the left and right child nodes. Calling make_shared ensures these are
    * created on the heap. empty is a hack to make create_aabb_tree return without
    * performing any operations since the constructor for AABBTree (which makes a 
    * a call to create_aabb_tree) will run when make_shared is called.
    */
    const std::vector<std::shared_ptr<Object>> dummy_empty;

    /*
    * Only create a new AABBTree node if two or more elements remain in each half.
    * If only one element remains in a given half, point node's pointer directly to
    * the object (i.e. do not wrap the element inside an AABBTree node).
    */
    if (low == median_idx) {
        node.left = objects[low];
    }
    else {
        std::shared_ptr<AABBTree> left_volume = std::make_shared<AABBTree>(dummy_empty, a_depth + 1);
        create_aabb_tree(objects, *left_volume, low, median_idx, a_depth + 1);
        node.left = left_volume;
    }

    if (median_idx + 1 == high) {
        node.right = objects[high];
    }
    else {
        std::shared_ptr<AABBTree> right_volume = std::make_shared<AABBTree>(dummy_empty, a_depth + 1);
        create_aabb_tree(objects, *right_volume, median_idx + 1, high, a_depth + 1);
        node.right = right_volume;
    }
}

AABBTree::AABBTree(const std::vector<std::shared_ptr<Object> > & objects, int a_depth): 
  depth(std::move(a_depth)), 
  num_leaves(objects.size())
{
    /* Make mutable copy of the object pointers so that we can sort it */
    std::vector<std::shared_ptr<Object>> objects_cpy = objects; 

    create_aabb_tree(objects_cpy, *this, 0, static_cast<int>(objects_cpy.size()) - 1, a_depth);
}
