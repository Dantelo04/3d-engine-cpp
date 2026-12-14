// BVH (Bounding Volume Hierarchy): árbol de cajas envolventes para que cada rayo
// sólo pruebe los objetos cercanos en vez de todos. Se reconstruye cada frame en CPU
// (es muy barato para unos cientos de objetos) y se sube a la GPU.
#pragma once
#include <vector>
#include "../physics/RigidBody.h"

// Estructuras con el layout std430 que espera el compute shader.
struct GpuObject {
    float posType[4];     // xyz = centro, w = tipo (0 esfera, 1 caja)
    float sizeMat[4];     // xyz = semi-extensión (esfera: x = radio), w = material (+8 si resaltado)
    float colorRough[4];  // rgb = color, w = rugosidad
    float rotRow[3][4];   // filas de la matriz de rotación
};

struct GpuNode {
    float bmin[3];
    int leftOrFirst;  // nodo interno: índice del hijo izquierdo (el derecho es +1); hoja: primer objeto
    float bmax[3];
    int count;        // 0 = nodo interno; >0 = hoja con 'count' objetos
};

class Bvh {
public:
    // Construye el árbol. 'objects' queda reordenado para que cada hoja sea un rango contiguo.
    void build(const std::vector<RigidBody>& bodies, std::vector<GpuObject>& objects);
    const std::vector<GpuNode>& nodes() const { return nodes_; }

private:
    struct Item {
        Vec3 bmin, bmax, center;
        int index;
    };
    void subdivide(int nodeIndex, int first, int count);
    std::vector<Item> items_;
    std::vector<GpuNode> nodes_;
};
