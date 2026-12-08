#include "box2d/id.h"
#include "box2d/math_types.h"
#include "materials.h"
#include "app.h"
#include <cmath>
const float JOSTLE_THRESHOLD = 0.01f;
const int PIXELS_PER_METRE = 100;
const float SQRT_PIXELS_PER_METRE = std::sqrt(PIXELS_PER_METRE);

// Strength of gravity in m/s. Also applies to pixels
const float GRAVITY_MAGNITUDE = 10;
// Loss in velocity after a pixel fails to move, so static areas tend to 0 motion
const float FRICTION = 0.96;

struct RigidbodyObject;

int next_direction(DataPoint* data,int step);

void toggle_debug_display();
/**
 *  @param data the pixel being affected
 *  @param body the id of the body containing the pixels
 *  @param force gravity, acceleration & angular velocity to be applied to the pixel
 */
void update_forces(DataPoint* data, b2BodyId body, b2Vec2 force);

// Takes two positions and swaps their data in the databuffer
void swap_cells(
        RigidbodyObject* ro,
        size_t indexA, size_t indexB
);
void swap_cells(
        RigidbodyObject* ro,
        int x1, int y1, 
        int x2, int y2
);

// Sets the material at a given position, replacing air
char spawn_material(
        RigidbodyObject* ro,
        size_t x, size_t y, 
        char material_id, 
        float x_vel, float y_vel
);
char spawn_material(
        RigidbodyObject* ro,
        size_t x, 
        size_t y, 
        char material_id
);
char spawn_material(
        RigidbodyObject* ro,
        size_t index,
        char material_id,
        b2Vec2 vel
);
/**
 *  Update the simulation using margolus neighbourhoods
 *  @param material_data Information about each material loaded from the materials.json file
 *  @param data_buffer The world state
 *  @param dirty Marks which cells need to be updated and which can be left
 *  @param step Simulation step
 *  
 */
void simple_margolus_update(
        RigidbodyObject* ro,
        long step,
        float dt
);

void update(
    RigidbodyObject* ro,
    int direction, 
    int nx, int ny
);

/**
 *  Stores the data for rendering one quad. 
    glBindTexture(GL_TEXTURE_2D, objects[0].textureID);
 *  Should use a texture that is updated using the falling sand logic
 */
struct BodyInstance {
    float x_pos; float y_pos;
    float x_scale; float y_scale;
    float angle; 
    float textureLayer;
    float width; float height;
};

/**
 *  Stores all the necessary data for a rigidbody object
 *  - size_t bi_id;
 *  - GLuint textureID;
 *  - b2BodyId b2d_id;
 *  - size_t width;  width in pixels
 *  - size_t height; height in pixels
 *  - std::vector<char> render_buffer;
 *  - std::vector<char> dirty;
 *  - std::vector<DataPoint> data_buffer;
 */
struct RigidbodyObject {
    size_t bi_id;
    size_t textureLayer;
    b2BodyId b2d_id;
    size_t width; 
    size_t height;
    std::vector<char> render_buffer;
    std::vector<char> dirty;
    std::vector<char> is_stale;
    std::vector<DataPoint> data_buffer;
    bool jostled;
    b2Vec2 last_linear_velocity;
    b2Vec2 acceleration;
    std::vector<RigidbodyObject*> connections; /* where will materils go after leaving this object? */
    RigidbodyObject(size_t nbi_id, size_t ntextureLayer, b2BodyId nb2d_id,
            size_t nwidth, size_t nheight) {
        bi_id = nbi_id;
        textureLayer = ntextureLayer;
        b2d_id = nb2d_id;
        width = nwidth;
        height = nheight;
        render_buffer = std::vector<char>(width * height,'V');
        dirty = std::vector<char>(width * height,STALE_TIME);
        is_stale = std::vector<char>(width * height,false);
        data_buffer = std::vector<DataPoint>(width * height,{'V'});
        connections = {};
        jostled=false;
        for (int i = 0; i < width; i++) {
            data_buffer[i] = {'R'};
            data_buffer[(height-1)*width + i] = {'R'};
        }
        for (int i = 0; i < height; i++) {
            data_buffer[(i) * width] = {'R'};
            data_buffer[(i)*width + width - 1] = {'R'};
        }
    }

    void rigidbody_update(std::vector<BodyInstance> &raw_objects);
    void fallingsand_update(int step, float dt);

    ~RigidbodyObject() {
        // glDeleteTextures(1, &textureID);
        // don't need to call this for vectors, they are destructed automatically
    }
};

/**
 *  Add a new body to the world using the instance data and B2D ID
 */
void add_body(BodyInstance bi,GLuint textureID, b2BodyId b2d_id,size_t width, size_t height);
/**
 *  Create a new b2d object and instance data using the given params. Add this to the simulation.
 */
void add_body(b2WorldId worldId, bool is_dynamic, float x_pos, float y_pos, float x_scale, float y_scale);
/**
 *  Create the initial world
 */
b2WorldId box2d_init();

/**
 *  Update the world and the instance data
 */
void box2d_update(b2WorldId worldId,GLint camera_loc);

/**
 *  Update the falling sand within each object
 */
void fallingsand_update(long step, float dt);
/**
 *  Bind the vertex data to be drawn
 */
void box2d_bind();
/**
 *  Draw the box2d objects
 */
void box2d_draw();

void clear_textures();
