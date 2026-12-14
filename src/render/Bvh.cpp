#include "Bvh.h"
#include <algorithm>

namespace {
GpuObject toGpu(const RigidBody& b) {
    GpuObject o{};
    o.posType[0] = b.position.x;
    o.posType[1] = b.position.y;
    o.posType[2] = b.position.z;
    o.posType[3] = float(int(b.shape));
    if (b.shape == Shape::Sphere) {
        o.sizeMat[0] = o.sizeMat[1] = o.sizeMat[2] = b.radius;
    } else {
        o.sizeMat[0] = b.halfExtents.x;
        o.sizeMat[1] = b.halfExtents.y;
        o.sizeMat[2] = b.halfExtents.z;
    }
    o.sizeMat[3] = float(int(b.material)) + (b.highlighted ? 8.0f : 0.0f);
    o.colorRough[0] = b.color.x;
    o.colorRough[1] = b.color.y;
    o.colorRough[2] = b.color.z;
    o.colorRough[3] = b.roughness;
    for (int r = 0; r < 3; ++r) {
        o.rotRow[r][0] = b.rotation.r[r].x;
        o.rotRow[r][1] = b.rotation.r[r].y;
        o.rotRow[r][2] = b.rotation.r[r].z;
        o.rotRow[r][3] = 0.0f;
    }
    return o;
}
}  // namespace

void Bvh::build(const std::vector<RigidBody>& bodies, std::vector<GpuObject>& objects) {
    items_.clear();
    nodes_.clear();
    objects.clear();
    if (bodies.empty()) return;

    items_.reserve(bodies.size());
    for (int i = 0; i < int(bodies.size()); ++i) {
        Item it;
        bodies[i].aabb(it.bmin, it.bmax);
        it.center = (it.bmin + it.bmax) * 0.5f;
        it.index = i;
        items_.push_back(it);
    }
    nodes_.reserve(items_.size() * 2);
    nodes_.push_back(GpuNode{});
    subdivide(0, 0, int(items_.size()));

    objects.reserve(items_.size());
    for (const Item& it : items_) objects.push_back(toGpu(bodies[it.index]));
}

void Bvh::subdivide(int nodeIndex, int first, int count) {
    Vec3 bmin(1e30f, 1e30f, 1e30f), bmax(-1e30f, -1e30f, -1e30f);
    Vec3 cmin = bmin, cmax = bmax;
    for (int i = first; i < first + count; ++i) {
        bmin = vmin(bmin, items_[i].bmin);
        bmax = vmax(bmax, items_[i].bmax);
        cmin = vmin(cmin, items_[i].center);
        cmax = vmax(cmax, items_[i].center);
    }
    GpuNode& node = nodes_[nodeIndex];
    for (int k = 0; k < 3; ++k) {
        node.bmin[k] = bmin[k];
        node.bmax[k] = bmax[k];
    }

    if (count <= 2) {
        node.leftOrFirst = first;
        node.count = count;
        return;
    }
    // Dividir por la mediana del eje más largo de los centros
    Vec3 ext = cmax - cmin;
    int axis = (ext.x > ext.y && ext.x > ext.z) ? 0 : (ext.y > ext.z ? 1 : 2);
    int mid = first + count / 2;
    std::nth_element(items_.begin() + first, items_.begin() + mid, items_.begin() + first + count,
                     [axis](const Item& a, const Item& b) { return a.center[axis] < b.center[axis]; });

    int left = int(nodes_.size());
    nodes_.push_back(GpuNode{});
    nodes_.push_back(GpuNode{});
    // ¡Ojo! push_back puede invalidar 'node': volvemos a indexar.
    nodes_[nodeIndex].leftOrFirst = left;
    nodes_[nodeIndex].count = 0;
    subdivide(left, first, mid - first);
    subdivide(left + 1, mid, first + count - mid);
}
