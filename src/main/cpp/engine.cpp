#include "engine.h"
#include "app.h"
#include "box2d/box2d.h"
#include "box2d/id.h"
#include "box2d/math_functions.h"
#include "box2d/math_types.h"
#include "materials.h"
#include "util.h"
#include <GL/gl.h>
#define _USE_MATH_DEFINES
#include <cmath>
#include <math.h>
#include <unordered_map>
#include <vector>
#include<numbers>

// Array storing all textures for object data
GLuint textureArrayID;
// Stores TRUE if a texture layer is assigned, otherwise FALSE
std::vector<bool> layers = std::vector<bool>(MAX_OBJECTS,false);
bool debug_display = false;
int MAX_UPDATES2 = MAX_UPDATES * MAX_UPDATES;

void toggle_debug_display() { 
    debug_display = !debug_display; 
    std::cout << "debug: " << debug_display << "\n";
}

float rand_range(float start, float end) {
    // Source - https://stackoverflow.com/a/686373
    return start + static_cast <float> (rand()) /( static_cast <float> (RAND_MAX/(end-start)));
}

// Simulated rigidbody objects
std::vector<RigidbodyObject> objects;
// Object data to be drawn
std::vector<BodyInstance> raw_objects;

// Takes two positions and swaps their data in the databuffer
void swap_cells(
        RigidbodyObject* ro,
        size_t indexA, 
        size_t indexB
        ) {
    DataPoint tmp = ro->data_buffer[indexA];
    ro->data_buffer[indexA] = ro->data_buffer[indexB];
    ro->data_buffer[indexB] = tmp;
}
void swap_cells(
        RigidbodyObject* ro,
        int x1, int y1, 
        int x2, int y2
        ){
    swap_cells(
            ro,
            (y1%ro->height) * ro->width + (x1%ro->width), 
            (y2%ro->height) * ro->width + (x2%ro->width)
            );
}

// Sets the material at a given position, replacing air
void spawn_material(
        RigidbodyObject* ro,
        int x, int y, 
        char material_id, 
        float x_vel, float y_vel
        ){
    if (ro->data_buffer[y * ro->width + x].material == ' ') {
        ro->data_buffer[y * ro->width + x].material = material_id;
        ro->data_buffer[y * ro->width + x].vel = {x_vel,y_vel};
        ro->data_buffer[y * ro->width + x].frame_x_vel = 0;
        ro->data_buffer[y * ro->width + x].frame_y_vel = 0;
        ro->data_buffer[y * ro->width + x].chunk_id = 0;
        ro->data_buffer[y * ro->width + x].body_id = 0;
        ro->dirty[y * ro->width + x] = 0; 
    }
}
void spawn_material(
        RigidbodyObject* ro,
        int x, 
        int y, 
        char material_id
        ){
    spawn_material(ro,x, y,material_id, 0,0);
}

// Return the index of the largest of four floats, using 3 conditionals
int largest_of_four(float A, float B, float C, float D) {
    // If the total momentum is beneath a threshold, we stop moving.
    // Else return the cell with the biggest momentum
    if (A >= B) {
        if (A >= C) {
            if (A >= D) {
                // A is largest
                return 0;
            }   else {
                // D is largest
                return 3;
            }
        }   else {
            if (C >= D) {
                // C is largest
                return 2;
            }   else {
                // D is largest
                return 3;
            }
        }
        // B > A case
    }   else {
        if (B >= C) {
            if (B >= D) {
                // A is largest
                return 1;
            }   else {
                // D is largest
                return 3;
            }
        }   else {
            if (C >= D) {
                // C is largest
                return 2;
            }   else {
                // D is largest
                return 3;
            }
        }
    }
}

/**
 *  Apply friction and gravity to the particle's velocities.
 *  Reset the frame_velocity, i.e. how much the particle has moved this frame
 *  x_vel of 1 means move facing west by 1 update
 *  @param data the particle that is being updated.
 */
void update_forces(Material* material_data, DataPoint* data, b2BodyId body, b2Vec2 force) {

    switch (material_data[data->material].state) {
        case GAS: if (data->material == ' ') return;
        case SOLID: return;
    }

    data->frame_x_vel = 0;
    data->frame_y_vel = 0;

    // apply gravity
    data->vel += force;
    // clamp speed to MAX_UPDATES / frame
    float magnitude = data->vel.x * data->vel.x + data->vel.y * data->vel.y;
    if (magnitude > MAX_UPDATES2) {
        data->vel.x = data->vel.x * MAX_UPDATES / std::sqrt(magnitude);
        data->vel.y = data->vel.y * MAX_UPDATES / std::sqrt(magnitude);
    }
    // apply friction
    // data->vel.x *= FRICTION;
    // data->vel.y *= FRICTION;
}

unsigned int randint(int step, int x, int y) {
    unsigned int bit = 0;
    for (int i = 0; i < 32; i++) {
        bit = bit << 1;
        bit |= ((step << 3) % 13)+1 >= (step + ((x * 31 + i + y * 37) << 5)) % 17;
    }
    return bit;
}

const float INVROOT2 = 0.7071067810;

b2Vec2 directions[] = {
    {0.0f,1.0f},
    {-INVROOT2,INVROOT2},
    {-1.0f,0.0f},
    {-INVROOT2,-INVROOT2},
    {0.0f,-1.0f},
    {INVROOT2,-INVROOT2},
    {1.0f,0.0f},
    {INVROOT2,INVROOT2}
};

/**
 *  Choose the next direction for the next update, based on the dominant particle's velocity (one with highest velocity^2 * mass^2)
 *  This should happen as many times per frame as necessary until everything has a |frame_x_vel| >= |x_vel| vica versa
 *  @param data the dominat particle that is being updated.
 */
int next_direction(Material* material_data, DataPoint* data,int step) {

    float magnitude = b2Length(data->vel);

    if (rand_range(0, MAX_UPDATES) > magnitude) { return -1; }

    float inv_magnitude = 1/magnitude;
    // float x_vel = data->vel.x - data->frame_x_vel;
    // float y_vel = data->vel.y - data->frame_y_vel;

    // Randomly choose between 8 directions (4 cardinals and 50/50 of each)

    // Assign a dominance to each direction
    // Generate a random number and based on the distribution of dominance values choose this direction

    // Compute dot product with each normalised vector for each direction and strength = how aligned this is to the vecloity
    // We set a threshold e.g. 0 for water and 0.5 for powders for which directions we can move in

    // How aligned the velocity is with each cardinal direction + diagonal
    float strengths[8];
    float s_sum = 0;
    float threshold;

    // Dot products that are seen as valid directions to move in.
    // Threshold of 0 = any positive corrolation, e.g. a liquid
    // Threshold of INVROOT2 < t < 1 = positive corrolation must be in this direction or an adjacent diagonal direction e.g. a powder.
    switch(material_data[data->material].state) {
        case POWDER: threshold = 0.8f; break;
        case LIQUID: threshold = 0.0f; break;
        default: threshold = 0.0f;
    }

    for (int i = 0; i < 8; i++) {
        strengths[i] = b2Dot(data->vel,directions[i]) * inv_magnitude;
        if (strengths[i] > threshold) { s_sum += strengths[i]; }
    }

    // Pick a random point somewhere in the valid directions
    float selection = rand_range(0, s_sum);

    // Calculate which direction this point corresponds to.
    for (int i = 0; i < 8; i++) {
        if (strengths[i] > threshold) { selection -= strengths[i]; }
        if (selection <= 0) { 
            if (i % 2 == 1) {
                bool choice = 0.5 < rand_range(0,1);
                i /= 2;
                if (choice) i++;
            }   else {
                i /= 2;
            }
            return i;
        }
    }


    // // float rotation_angle = atan2(x_vel, y_vel);
    // // Select which direction has the most magnitude
    // int rotation_direction = largest_of_four(y_vel, -x_vel, -y_vel, x_vel) % 4;
    // // int n_rotation_direction = (rotation_direction + 1) % 4;
    //
    // int direction = rotation_direction;
    //
    // switch (direction) {
    //     case 0:
    //         data->frame_y_vel++;
    //         if (data->frame_y_vel > data->vel.y) {
    //             data->frame_y_vel = data->vel.y;
    //         }
    //         break;
    //     case 1:
    //         data->frame_x_vel--;
    //         if (data->frame_x_vel < data->vel.x) {
    //             data->frame_x_vel = data->vel.x;
    //         }
    //         break;
    //     case 2:
    //         data->frame_y_vel--;
    //         if (data->frame_y_vel < data->vel.y) {
    //             data->frame_y_vel = data->vel.y;
    //         }
    //         break;
    //     case 3:
    //         data->frame_x_vel++;
    //         if (data->frame_x_vel > data->vel.x) {
    //             data->frame_x_vel = data->vel.x;
    //         }
    //         break;
    // }

    return -1;
}

// The order in which top left, top right, bottom left and bottom right cells
// are interpretted to "trick" the simulation into giving the right logic.
// 0,1,2,3 -> 1,3,0,2 rotates the rules to work horizontally.
// 2 more rules for each reflection
int orderings[] = {
    //N:
    0,1,2,3,
    //E:
    1,3,0,2,
    //S:
    3,2,1,0,
    //W:
    2,0,3,1,
};

void update(
        Material* material_data, 
        RigidbodyObject* ro,
        int direction, 
        int nx, int ny, 
        size_t chunk_size
        ) {
    // Basecase: no velocities in the cell so just return
    if (direction == -1) {
        return;
    }
    // Else, update in the given direction
    direction = direction % 4;

    size_t indicies[] = {
        ny * (chunk_size) + nx,                                      // [' ]
        ny * (chunk_size) + (nx+1) % chunk_size,                     // [ ']
        (((ny+1)%chunk_size) * (chunk_size)) + nx,                   // [. ]
        (((ny+1)%chunk_size) * (chunk_size)) + (nx+1) % chunk_size   // [ .]
    };


    // Which direction is "up"? 0 -> North, 1 -> East etc.
    // We assume direction is 0, then calculate what it should be for this cell

    int index1 = indicies[orderings[4 * direction + 0]];
    int index2 = indicies[orderings[4 * direction + 1]];
    int index3 = indicies[orderings[4 * direction + 2]];
    int index4 = indicies[orderings[4 * direction + 3]];
    // Get the data from the cell, oriented with the top cells pointing towards [direction] 
    // and the bottom cells pointing away.


    DataPoint &tl = ro->data_buffer[index1];
    DataPoint &tr = ro->data_buffer[index2];
    DataPoint &bl = ro->data_buffer[index3];
    DataPoint &br = ro->data_buffer[index4];

    bool is_x = direction == 1 || direction == 3;

    // Get the corresponding densities and states
    int tl_density = material_data[tl.material].density;
    int tr_density = material_data[tr.material].density;
    int bl_density = material_data[bl.material].density;
    int br_density = material_data[br.material].density;

    int tl_state = material_data[tl.material].state;
    int tr_state = material_data[tr.material].state;
    int bl_state = material_data[bl.material].state;
    int br_state = material_data[br.material].state;

    bool swapped = false;

    /** Defines the rules for when to swap cells **/

    // Constant, related to the "shape" of the object, not really relevant here
    float cooficient = 0.1 / PIXELS_PER_METRE / PIXELS_PER_METRE;

    // Vertical rules, [' ] -> [. ] & [ '] -> [ .] (and [''] -> [..])
    if (tl_density > bl_density) {
        if ((tl_state == POWDER || tl_state == LIQUID || tl_state == GAS) && bl_state != SOLID) {
            float density_dif = bl_density;
            float speed2 = b2LengthSquared(tl.vel);
            b2Vec2 resisitance = {0,-cooficient * density_dif * speed2};
            // tl.vel += resisitance;
            swap_cells(ro,index1,index3);
            swapped = true;
        }
    }
    if (tr_density > br_density) {
        if ((tr_state == POWDER || tr_state == LIQUID || tr_state == GAS) && br_state != SOLID) {
            float density_dif = br_density;
            float speed2 = b2LengthSquared(tr.vel);
            b2Vec2 resisitance = {0,-cooficient * density_dif * speed2};
            // tr.vel += resisitance;
            swap_cells(ro,index2,index4);
            swapped = true;
        }
    }

    // Diagonal rules, [: ] -> [..] & [ :] -> [..] 
    if (!swapped && tl_density > br_density) {
        if ((tl_state == POWDER || tl_state == LIQUID || tl_state == GAS) && br_state != SOLID) {
            float density_dif = br_density;
            float speed2 = b2LengthSquared(tl.vel);
            b2Vec2 resisitance = {-INVROOT2,-INVROOT2 * cooficient * density_dif * speed2};
            // tl.vel += resisitance;
            swap_cells(ro,index1,index4);
            swapped = true;
        }
    }
    if (!swapped && tr_density > bl_density) {
        if ((tr_state == POWDER || tr_state == LIQUID || tr_state == GAS) && bl_state != SOLID) {
            float density_dif = bl_density;
            float speed2 = b2LengthSquared(tr.vel);
            b2Vec2 resisitance = {INVROOT2,-INVROOT2 * cooficient * density_dif * speed2};
            // tr.vel += resisitance;
            swap_cells(ro,index2,index3);
            swapped = true;
        }
    }
    // Horizontal rules, [. ] -> [ .] & [:.] -> [.:] (and their mirrors)
    if (!swapped && tl_density > tr_density) {
        if ((tl_state == LIQUID || tl_state == GAS) && tr_state != SOLID) {
            float density_dif = tr_density;
            float speed2 = b2LengthSquared(tl.vel);
            b2Vec2 resisitance = {-cooficient * density_dif * speed2,0};
            // tl.vel += resisitance;
            swap_cells(ro,index1,index2);
            swapped = true;
        }
    }
    if (!swapped && bl_density > br_density) {
        if ((bl_state == LIQUID || bl_state == GAS) && br_state != SOLID) {
            float density_dif = br_density;
            float speed2 = b2LengthSquared(bl.vel);
            b2Vec2 resisitance = {-cooficient * density_dif * speed2,0};
            // bl.vel += resisitance;
            swap_cells(ro,index3,index4);
            swapped = true;
        }
    }
    if (!swapped && tr_density > tl_density) {
        if ((tr_state == LIQUID || tr_state == GAS) && tl_state != SOLID) {
            float density_dif = tl_density;
            float speed2 = b2LengthSquared(tr.vel);
            b2Vec2 resisitance = {cooficient * density_dif * speed2,0};
            // tr.vel += resisitance;
            swap_cells(ro,index2,index1);
            swapped = true;
        }
    }
    if (!swapped && br_density > bl_density) {
        if ((br_state == LIQUID || br_state == GAS) && bl_state != SOLID) {
            float density_dif = bl_density;
            float speed2 = b2LengthSquared(br.vel);
            b2Vec2 resisitance = {cooficient * density_dif * speed2,0};
            // br.vel += resisitance;
            swap_cells(ro,index4,index3);
            swapped = true;
        }
    }

    // See if this works for multiple steps / frame
    if (swapped) {
        ro->dirty[index1] = 0;
        ro->dirty[index2] = 0;
        ro->dirty[index3] = 0;
        ro->dirty[index4] = 0;
    }   else {
        ro->is_stale[index1] = true;
        ro->is_stale[index2] = true;
        ro->is_stale[index3] = true;
        ro->is_stale[index4] = true;
    }
}


void RigidbodyObject::rigidbody_update(std::vector<BodyInstance> &raw_objects) {
    // Refresh the acceleration values
    b2Pos position = b2Body_GetPosition(b2d_id);
    b2Rot rotation = b2Body_GetRotation(b2d_id);
    b2Vec2 velocity = b2Body_GetLinearVelocity(b2d_id);

    raw_objects[bi_id].angle = b2Rot_GetAngle(rotation);
    raw_objects[bi_id].x_pos = position.x;
    raw_objects[bi_id].y_pos = -position.y;

    
    acceleration = velocity - last_linear_velocity;

    last_linear_velocity = velocity;
}

void RigidbodyObject::fallingsand_update(Material material_data[], int step) {
    for (int i = width / 2 - 5; i < width/2 + 5; i++) {
        spawn_material(this, i, 1, 'W');
    }

    simple_margolus_update(
            material_data,
            this,
            step
            );

    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            if (!debug_display) render_buffer[y*width + x] = data_buffer[y * width + x].material;
            if (debug_display)  render_buffer[y*width + x] = dirty[y * width + x];
        }
    }

    // Use the data_buffer to compute the next gamestate, and update what the render_buffer sees.
    // render_buffer = update_step(render_buffer,data_buffer,dirty,step,1);

    // step = step + 1;

    // Update the texture to store the render_buffer's data.
    glBindTexture(GL_TEXTURE_2D_ARRAY, textureArrayID);
    // TODO potentially we could create an atlas and store multiple textures with offsets?
    // prob more optimal to store 1 texture per object with exact size
    glTexSubImage3D(
            GL_TEXTURE_2D_ARRAY, 0, 
            /*xoffset=*/0, /*yoffset=*/0, /*zoffset=*/textureLayer, 
            width, height,1, 
            GL_RED, 
            GL_UNSIGNED_BYTE, 
            render_buffer.data()
            );
    glBindTexture(GL_TEXTURE_2D, 0);
}

/**
 *  Computes the next value for the data_buffer, at the given cell position.
 *  Mimics the GPU code for a single thread
 *  @param 
 */
void simple_margolus_update(
        Material* material_data, 
        RigidbodyObject* ro,
        long step
        ) {
    // return ro->data_buffer;
    b2Rot rotation = b2Body_GetRotation(ro->b2d_id);
    // rotation in radians
    float rotation_r = -b2Rot_GetAngle(rotation);


    float angular_vel = b2Body_GetAngularVelocity(ro->b2d_id);
    if (abs(ro->acceleration.x) + abs(ro->acceleration.y) > JOSTLE_THRESHOLD || angular_vel > JOSTLE_THRESHOLD) {
        ro->jostled = true;
    }


    // The force imparted on every pixel.
    // This = gravity + other y acceleration, + perpendicular of x acceleration.
    b2Vec2 force = {
        (GRAVITY_MAGNITUDE/SQRT_PIXELS_PER_METRE) * sin(rotation_r) +
            ro->acceleration.y * sin(rotation_r) -
            ro->acceleration.x * cos(rotation_r),
        (GRAVITY_MAGNITUDE/SQRT_PIXELS_PER_METRE) * cos(rotation_r) + 
            ro->acceleration.y * cos(rotation_r) +
            ro->acceleration.x * sin(rotation_r),
    };

    // Distance from centre of the body
    b2Vec2 from_centre;

    for (int y = 0; y < ro->height; y++) {
        for (int x = 0; x < ro->width; x++) {
            if (ro->is_stale[y * ro->width + x] && ro->dirty[y * ro->width + x] < STALE_TIME) ro->dirty[y * ro->width + x] ++;
            // Vector from the centre of the body to each pixel. This is then rotated to give the perpendicular force vector
            from_centre = {-((float)(ro->height) / 2 - y), (float)(ro->width) / 2 - x};
            // Moment = distance from centre * angular velocity, applied perpendicular to the centre
            b2Vec2 n_force = force + (from_centre * (angular_vel / PIXELS_PER_METRE));
            // Update the forces stored inside each pixel
            update_forces(
                    material_data,
                    &ro->data_buffer[y * ro->width + x],
                    ro->b2d_id,
                    n_force
                    );
        }
    }

    bool resolved_velocity = false;
    int i = 0;
    // Update i times.
    while (!resolved_velocity && i < MAX_UPDATES) {
        resolved_velocity = true;
        for (int y = 0; y < ro->height / 2; y++) {
            for (int x = 0; x < ro->width / 2; x++) {

                float force_update = 0;
                int chunk_size = ro->width;

                // Get the normalised x,y position for the top left corner
                int nx = 2*x + ((step+i)%2);
                int ny = 2*y + ((step+i)%2);

                // This isn't really working, without a solid rock barrier we get corruption at the world edge
                if (nx >= ro->width-1 || nx < 0 || ny >= ro->height-1 || ny < 0) continue;

                // If there are no dirty cells we can skip
                if (ro->jostled &&
                        ro->dirty[ny * (chunk_size) + nx] >= STALE_TIME &&                                      // [' ]
                        ro->dirty[ny * (chunk_size) + (nx+1) % chunk_size] >= STALE_TIME &&                     // [ ']
                        ro->dirty[(((ny+1)%chunk_size) * (chunk_size)) + nx] >= STALE_TIME &&                   // [. ]
                        ro->dirty[(((ny+1)%chunk_size) * (chunk_size)) + (nx+1) % chunk_size] >= STALE_TIME     // [ .]
                   ) {ro->jostled = false; continue; }

                int indicies[] = {
                    ny * (chunk_size) + nx,                                      // [' ]
                    ny * (chunk_size) + (nx+1) % chunk_size,                     // [ ']
                    (((ny+1)%chunk_size) * (chunk_size)) + nx,                   // [. ]
                    (((ny+1)%chunk_size) * (chunk_size)) + (nx+1) % chunk_size   // [ .]
                };


                // Which direction is "up"? 0 -> North, 1 -> East etc.
                // We assume direction is 0, then calculate what it should be for this cell
                int direction = 0;

                int index1 = ny * (chunk_size) + nx;
                int index2 = ny * (chunk_size) + (nx+1)%chunk_size;
                int index3 = ((ny+1)%chunk_size) * (chunk_size) + nx;
                int index4 = ((ny+1)%chunk_size) * (chunk_size) + (nx+1) % chunk_size;

                // Get the data from the cell, oriented with the top cells pointing towards [direction] 
                // and the bottom cells pointing away.
                DataPoint tl = ro->data_buffer[index1];
                DataPoint tr = ro->data_buffer[index2];
                DataPoint bl = ro->data_buffer[index3];
                DataPoint br = ro->data_buffer[index4];

                // Apply changed forces
                int tl_density = material_data[tl.material].density;
                int tr_density = material_data[tr.material].density;
                int bl_density = material_data[bl.material].density;
                int br_density = material_data[br.material].density;

                // Calculate the momentum for each cell (sqaured length of velocity * density)
                // The highest momentum determines which direction this cell should update in.
                // Should account for the frame distance travelled
                float momentum_tl =  (tl.vel.x - tl.frame_x_vel) * (tl.vel.x - tl.frame_x_vel)
                    +   (tl.vel.y - tl.frame_y_vel) * (tl.vel.y-tl.frame_y_vel);
                float momentum_tr =   (tr.vel.x - tr.frame_x_vel) * (tr.vel.x - tr.frame_x_vel)
                    +   (tr.vel.y - tr.frame_y_vel) * (tr.vel.y-tr.frame_y_vel);
                float momentum_bl =   (bl.vel.x - bl.frame_x_vel) * (bl.vel.x - bl.frame_x_vel)
                    +   (bl.vel.y - bl.frame_y_vel) * (bl.vel.y-bl.frame_y_vel);
                float momentum_br =   (br.vel.x - br.frame_x_vel) * (br.vel.x - br.frame_x_vel)
                    +  (br.vel.y - br.frame_y_vel) * (br.vel.y-br.frame_y_vel);
                // Move cells many times per update, moving as the dominant is moving for this update. Don't know initially how many times a given grid will need to update

                // Get the highest momentum and get the right direction from this.
                int dominant = largest_of_four(momentum_tl, momentum_tr, momentum_bl, momentum_br);
                // float grid_momentum = -1;
                // switch (dominant) {
                //     case 0: grid_momentum = momentum_tl; break;
                //     case 1: grid_momentum = momentum_tr; break;
                //     case 2: grid_momentum = momentum_bl; break;
                //     case 3: grid_momentum = momentum_br; break;
                // }
                // if (grid_momentum < 1) continue; 

                // std::cout << "Frame 1: |" << tl.vel.x << ":" << tl.frame_x_vel << "," << tl.vel.y << ":" << tl.frame_y_vel << " , " << tr.vel.x <<":" << tr.frame_x_vel << "," << tr.vel.y << ":" << tr.frame_y_vel << "|" << std::endl
                //           << "Frame 1: |" << bl.vel.x << ":" << bl.frame_x_vel << "," << bl.vel.y << ":" << bl.frame_y_vel << " , " << br.vel.x <<":" << br.frame_x_vel << "," << tr.vel.y << ":" << tr.frame_y_vel << "|" << std::endl;

                resolved_velocity = false;

                // Pick a direction based on which if the 4 cells has the most "momentum" (velocity * mass)
                switch (dominant) {
                    case 0: // TL
                        direction = next_direction(material_data,&tl,step);
                        break;
                    case 1: // TR
                        direction = next_direction(material_data,&tr,step);
                        break;
                    case 2: // BL
                        direction = next_direction(material_data,&bl,step);
                        break;
                    case 3: // BR
                        direction = next_direction(material_data,&br,step);
                        break;
                        // If we have 0 velocity, we don't need to update
                    default:
                        continue;
                }


                // std::cout << "Frame 2: |" << tl.vel.x << ":" << tl.frame_x_vel << "," << tl.vel.y << ":" << tl.frame_y_vel << " , " << tr.vel.x <<":" << tr.frame_x_vel << "," << tr.vel.y << ":" << tr.frame_y_vel << "|" << std::endl
                //           << "Frame 2: |" << bl.vel.x << ":" << bl.frame_x_vel << "," << bl.vel.y << ":" << bl.frame_y_vel << " , " << br.vel.x <<":" << br.frame_x_vel << "," << tr.vel.y << ":" << tr.frame_y_vel << "|" << std::endl;

                // tl, tr, bl or br have been updated by calling next_direction (potentially all 4) so this needs to be written BACK to 
                // the data_buffer
                ro->data_buffer[index1] = tl;
                ro->data_buffer[index2] = tr;
                ro->data_buffer[index3] = bl;
                ro->data_buffer[index4] = br;

                // Update the data_buffer by 1 frame and update the tl tr bl br pointers
                update(
                        material_data, 
                        ro, 
                        direction,
                        nx,
                        ny,
                        chunk_size
                );
            }
        }
        i++;
    }
}

void add_body(BodyInstance bi, size_t textureLayer, b2BodyId b2d_id,size_t width, size_t height) {
    if (objects.size() != raw_objects.size()) {
        LogError("object and object data vectors aren't the same size!");
    }
    if (objects.size() > MAX_OBJECTS) {
        LogError("Tried to add new object, but there are already " + std::to_string(objects.size()) + " / " + std::to_string(MAX_OBJECTS) + " objects!");
    }
    raw_objects.push_back(bi);
    size_t ind = raw_objects.size() - 1;
    // RigidbodyObject ro = 
    objects.push_back(RigidbodyObject(
                ind,
                textureLayer, 
                b2d_id,
                width,
                height
                ));
    for (int i = 0; i < width; i++) {
        for (int j = height / 2; j < height; j++) {
            spawn_material(&objects.back(), i, j, 'O');
        }
    }
}

void add_body(b2WorldId worldId, bool is_dynamic, float x_pos, float y_pos, float x_scale, float y_scale) {
    b2BodyDef bodyDef = b2DefaultBodyDef();
    if (is_dynamic) bodyDef.type = b2_dynamicBody;
    bodyDef.position = {x_pos, y_pos};
    b2BodyId b2d_id = b2CreateBody(worldId, &bodyDef);

    b2Polygon box = b2MakeBox(x_scale, y_scale);
    b2ShapeDef shapeDef = b2DefaultShapeDef();
    shapeDef.density = 1.0f;
    shapeDef.material.friction = 0.3f;

    b2CreatePolygonShape(b2d_id, &shapeDef, &box);


    // size in pixels (e.g. cm)
    size_t width  = PIXELS_PER_METRE * x_scale;
    size_t height = PIXELS_PER_METRE * y_scale;

    if (width > MAX_WIDTH || height > MAX_HEIGHT) {
        std::cerr << "Object exeeds maximum size!\n";
    }

    size_t i;
    for (i = 0; i < layers.size(); i++) {
        if (!layers[i]) {
            layers[i] = true;
            break;
        }
    }

    BodyInstance bi = {
        x_pos,y_pos,
        2 * x_scale,2 * y_scale,
        0,
        (float)i,
        (float)width / (float)MAX_WIDTH, 
        (float)height / (float)MAX_HEIGHT
    };
    add_body(bi,i,b2d_id,width,height);
}

b2WorldId box2d_init() {
    glGenTextures(1, &textureArrayID);
    glBindTexture(GL_TEXTURE_2D_ARRAY, textureArrayID);
    glTexImage3D(
            GL_TEXTURE_2D_ARRAY, 
            0, 
            GL_RED, 
            MAX_WIDTH, 
            MAX_HEIGHT, 
            MAX_OBJECTS,
            0, 
            GL_RED, 
            GL_UNSIGNED_BYTE, 
            nullptr
            );
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glBindTexture(GL_TEXTURE_2D_ARRAY, 0);

    b2WorldDef worldDef = b2DefaultWorldDef();
    worldDef.gravity = {0.0f, -GRAVITY_MAGNITUDE};
    b2WorldId worldId = b2CreateWorld(&worldDef);

    // Size in metres
    // add_body(worldId, true, -3.00f, 0.0f, 0.5f, 0.5f);
    // add_body(worldId, true, 0.0f, 0.0f, 0.75f, 0.75f);
    add_body(worldId, true, 0.00f, 0.0f, 2.00f, 2.00f);
    // add_body(worldId, false, -4.5f, 0.0f, 0.1f, 10.0f);
    // add_body(worldId, false, 4.5f,  0.0f, 0.1f, 10.0f);
    add_body(worldId, false, 0.0f, -2.50f, 10.0f, 0.1f);

    return worldId;
}

void box2d_update(b2WorldId worldId) {
    // // Not a good solution
    // float M_PI = 3.141592654;
    b2World_Step(worldId, 1.0f / (float)TARGET_FPS, B2D_SUBSTEP_COUNT);
    bool* key_state = get_key_state();
    for (RigidbodyObject &obj : objects) {
        if (key_state[GLFW_KEY_LEFT])  {
            b2Body_SetAngularVelocity(obj.b2d_id, M_PI);
        }   else if (key_state[GLFW_KEY_RIGHT])  {
            b2Body_SetAngularVelocity(obj.b2d_id, -M_PI);
        }   else {
            // b2Body_SetAngularVelocity(obj.b2d_id, 0);
        }
        if (key_state[GLFW_KEY_W])  {
            // b2Body_ApplyForceToCenter(obj.b2d_id, {1.0f,0.0f},false);
            b2Body_ApplyLinearImpulseToCenter(obj.b2d_id, {0.0f,1.0f}, true);
        }   else if (key_state[GLFW_KEY_A])  {
            // b2Body_ApplyForceToCenter(obj.b2d_id, {-1.0f,0.0f},false);
            b2Body_ApplyLinearImpulseToCenter(obj.b2d_id, {-1.0f,0.0f}, true);

        }   else if (key_state[GLFW_KEY_S])  {
            // b2Body_ApplyForceToCenter(obj.b2d_id, {-1.0f,0.0f},false);
            b2Body_ApplyLinearImpulseToCenter(obj.b2d_id, {0.0f,-1.0f}, true);
        }   else if (key_state[GLFW_KEY_D])  {
            // b2Body_ApplyForceToCenter(obj.b2d_id, {-1.0f,0.0f},false);
            b2Body_ApplyLinearImpulseToCenter(obj.b2d_id, {1.0f,0.0f}, true);
        }
        obj.rigidbody_update(raw_objects);
    }
}

void fallingsand_update(Material* material_data, long step) {
    for (RigidbodyObject &obj : objects) {
        obj.fallingsand_update(material_data,step);
    }
}
void box2d_bind() {
    glBufferSubData(GL_ARRAY_BUFFER, 0, raw_objects.size() * sizeof(BodyInstance), raw_objects.data());
}
void box2d_draw() {
    glBindTexture(GL_TEXTURE_2D_ARRAY, textureArrayID);
    glDrawArraysInstanced(GL_TRIANGLE_FAN, 0, 4, objects.size());
    glBindTexture(GL_TEXTURE_2D, 0);
}

void clear_textures() {
    glDeleteTextures(1, &textureArrayID);
}
