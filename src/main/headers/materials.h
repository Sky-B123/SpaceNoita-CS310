#ifndef MATERIALS 
#define MATERIALS
#include "util.h"

#include <stdlib.h>
#include "box2d/math_types.h"
// Information about a given material, from materials.json
// NOTE for code that should be OpenCL compatable, structs should always be used
// over classes, as OpenCL essentially has base C features only
struct Material {
    char name[128];
    char colour[8];
    int density = 0;
    int state   = POWDER;
};

// The data stored in each cell
struct DataPoint {
    char material = 'V';      // The material type stored
    b2Vec2 vel = {0,0};
    int chunk_id = 0;       // Assuming these will be useful in future
    int body_id = 0;
};

Material* get_material_data();

float* get_material_colour(char material_id);
float* get_material_colours();

Material get_material_data(char material_id);

int load_materials();
#endif
