#include "materials.h"
#include <algorithm>
#include <bitset>
#include <map>
#include <chrono>
#include <thread>
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include "app.h"

#include <cstdlib>

#include <fstream>
#include <iostream>

#include"util.h"
#include"engine.h"

Material* material_data = new Material[256];
float* colours = new float[256 * 3];


DataPoint* init_data_buffer(int w, int h) {
    DataPoint* data_buffer = new DataPoint[w*h];
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            data_buffer[y * w + x] = {
                'S',
                false
            };
        }
    }
    return data_buffer;
}

// char* update_step(char* render_buffer,DataPoint* data_buffer,char* dirty, long step,
//                     int num_updates, float player_x, float player_y) {
//
// }

// Use keypressed and keyreleased to track which keys are currently held down

#define NUM_KEYS 349

bool key_state[NUM_KEYS] = {};

bool* get_key_state() {return key_state;}

void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods) {

   if (key < 0 || key >= NUM_KEYS) {
        std::cout << "Invalid key error" << std::endl;
    }
    // Should handle unknown key (-1)
    // if (key == GLFW_KEY_UNKNOW) { return; }
    if(action == GLFW_PRESS) {
        key_state[key] = true;
        if (key == GLFW_KEY_SPACE) toggle_debug_display();
    }

    if(action == GLFW_RELEASE) {
        key_state[key] = false;
    }
}

float zoom = 4.0f;

void input(GLFWwindow* window) {
    zoom = 4.0f;
    // Iterate over all keys to see which are held or not
    for (int key = 0; key < NUM_KEYS; key++) {
        if (key_state[key] == false) continue;
        switch (key) {
            case GLFW_KEY_ESCAPE: 
                glfwSetWindowShouldClose(window, GLFW_TRUE);
                break;
            case GLFW_KEY_Z:
                zoom = 1.0f;
                break;
        }
    }
}


GLuint load_shader(std::string vertex_name, std::string fragment_name) {
    GLuint shader_program;
    std::string vertexShaderSource;
    std::string fragmentShaderSource;

    // Generate the shader program
    vertexShaderSource = get_shader_src(vertex_name);
    fragmentShaderSource = get_shader_src(fragment_name);

    if (vertexShaderSource.empty() || vertexShaderSource.data() == nullptr) {
        std::cout << "Failed to locate the vertex shader!";
        return -1;
    }
    if (fragmentShaderSource.empty() || fragmentShaderSource.data() == nullptr){
        std::cout << "Failed to locate the fragment shader!";
        return -1;
    }

    // Compile shaders with error checking
    GLuint vertexShader = compile_shader(vertexShaderSource.c_str(), GL_VERTEX_SHADER);
    GLuint fragmentShader = compile_shader(fragmentShaderSource.c_str(), GL_FRAGMENT_SHADER);
    //
    if (!vertexShader || !fragmentShader) {
        fprintf(stderr, "Shader compilation failed\n");
        return -1;
    }

    shader_program = glCreateProgram();
    glAttachShader(shader_program, vertexShader);
    glAttachShader(shader_program, fragmentShader);
    glLinkProgram(shader_program);

    // Check linking
    GLint success;
    glGetProgramiv(shader_program, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[4096];
        glGetProgramInfoLog(shader_program, 4096, NULL, infoLog);
        fprintf(stderr, "Shader linking failed: %s\n", infoLog);
        return -1;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    return shader_program;
}


int main(){
    std::cout << "entered!" << std::endl;
    GLFWwindow* window;

    // Stores pixel data to be rendered to the texture.
    GLuint pixel_vbo;
    GLuint vao;
    GLuint vertex_vbo;
    // Stores the quad vertices that we will render textures to.
    GLuint instance_vbo;


    float player_x = 0;
    float player_y = 0;

    float l_zoom = 4.0f;

    // ==================== Initialise window ======================

    glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);

    if (!glfwInit()) {
        std::cout << "Error initialising glfw!" << std::endl;
        return -1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWmonitor* monitor = glfwGetPrimaryMonitor();
    const GLFWvidmode* mode = glfwGetVideoMode(monitor);

    // Create fullscreen window
    window = glfwCreateWindow(mode->width, mode->height, "Sand Simulation", monitor, NULL);

    if (!window) {
        std::cout << "Failed to create the window!" << std::endl;
        return -1;
    }
    glfwMakeContextCurrent(window);

    std::cout << "Readying glew!" << std::endl;

    glewExperimental = GL_TRUE;
    GLenum glewStatus = glewInit();
    if (glewStatus != GLEW_OK) {
        std::cerr << "glewInit failed: " << glewGetErrorString(glewStatus) << std::endl;
        return -1;
    }
    // In core profile, glewInit often leaves a spurious GL_INVALID_ENUM from glGetStringi.
    // Consume it so it doesn't break later error checks.
    glGetError();

    // Verify the specific functions you're about to call actually loaded:
    if (!glGenBuffers || !glBindBuffer || !glBufferData) {
        std::cerr << "Critical GL functions missing — GLEW did not load them." << std::endl;
        return -1;
    }

    std::cout << "glewInit() succeeded" << std::endl;

    // =========================== Initialise buffers ===============

    for (int material_code = 0; material_code < 256; material_code++) {
        material_data[material_code] = {0};
    }
    load_materials(colours,material_data);

    // Create a VBO to hold our pixel data 
    glGenBuffers(1, &pixel_vbo);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pixel_vbo);
    glBufferData(GL_PIXEL_UNPACK_BUFFER, WORLD_WIDTH * WORLD_HEIGHT * sizeof(char), 
            NULL, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);

    // Create a texture to display

    GLuint instance_shader_program = load_shader("instance.vert", "instance.frag");

    glUseProgram(instance_shader_program);

    // Sends the material - colour data from materials.json to the shader
    GLint colours_loc = glGetUniformLocation(instance_shader_program, "colours");
    if (colours_loc == -1) {
        fprintf(stderr, "Warning: 'colours' uniform not found in shader\n");
    } else {
        glUniform1fv(colours_loc, 256 * 3, colours);
    } 
    // Sends the world dimensions to the shader    
    GLint world_size_loc = glGetUniformLocation(instance_shader_program, "uWorldSize");
    if (world_size_loc == -1) {
        fprintf(stderr, "Warning: 'uWorldSize' uniform not found in shader\n");
    }   else {
        glUniform2f(world_size_loc, WORLD_WIDTH, WORLD_HEIGHT);
    }
    GLint pixels_per_metre_loc = glGetUniformLocation(instance_shader_program, "uPixelsPerMetre");
    if (pixels_per_metre_loc == -1) {
        fprintf(stderr, "Warning: 'uPixelsPerMetre' uniform not found in shader\n");
    }   else {
        glUniform1f(pixels_per_metre_loc, PIXELS_PER_METRE);
    }
    GLint zoom_loc = glGetUniformLocation(instance_shader_program, "uZoom");
    if (zoom_loc == -1) {
        fprintf(stderr, "Warning: 'uZoom' uniform not found in shader\n");
    }   else {
        glUniform1f(zoom_loc, zoom);
    }
    float unit_quad[] = {
        // positions   // texture coords
        -0.5f,  0.5f,  0.0f, 1.0f,  // top-left
        -0.5f, -0.5f,  0.0f, 0.0f,  // bottom-left
         0.5f, -0.5f,  1.0f, 0.0f,   // bottom-right
         0.5f,  0.5f,  1.0f, 1.0f    // top-right
    };


    glGenBuffers(1, &vertex_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vertex_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(unit_quad), unit_quad, GL_STATIC_DRAW);

    // Create VAO and VBO for the objects
    glGenBuffers(1, &instance_vbo);
    glBindBuffer(GL_ARRAY_BUFFER, instance_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(BodyInstance) * MAX_OBJECTS, nullptr, GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glGenVertexArrays(1, &vao);
    glBindVertexArray(vao);

    // --- per-vertex: the unit quad ---
    glBindBuffer(GL_ARRAY_BUFFER, vertex_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(unit_quad), unit_quad, GL_STATIC_DRAW);

    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4*sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4*sizeof(float), (void*)(2*sizeof(float)));
    glEnableVertexAttribArray(1);

    // --- per-instance: the instance buffer ---
    glBindBuffer(GL_ARRAY_BUFFER, instance_vbo);
    const GLsizei stride = sizeof(BodyInstance);

    // Add x,y
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)offsetof(BodyInstance, x_pos));
    glEnableVertexAttribArray(2);
    glVertexAttribDivisor(2, 1);

    // Add sx,sy
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride, (void*)offsetof(BodyInstance, x_scale));
    glEnableVertexAttribArray(3);
    glVertexAttribDivisor(3, 1);

    // Add rotation
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, stride, (void*)offsetof(BodyInstance, angle));
    glEnableVertexAttribArray(4);
    glVertexAttribDivisor(4, 1);

    // Add texture layer
    glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, stride, (void*)offsetof(BodyInstance, textureLayer));
    glEnableVertexAttribArray(5);
    glVertexAttribDivisor(5, 1);

    glVertexAttribPointer(6, 2, GL_FLOAT, GL_FALSE, stride,
        (void*)offsetof(BodyInstance, width));
    glEnableVertexAttribArray(6);
    glVertexAttribDivisor(6, 1);

    glBindVertexArray(0);


    // Position attribute
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // Texture coord attribute
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);  // Unbind

    glfwSetKeyCallback(window, key_callback);
    // =============== Engine setup ============================

    // =============== Main Loop ===============================
    unsigned long step = 0;

    int NUM_UPDATES = 1;

    srand (static_cast <unsigned> (time(0)));

    // const auto FRAME_DURATION = duration<double>(1.0 / TARGET_FPS);
    const std::chrono::steady_clock::duration FRAME_DURATION = 
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(1.0 / TARGET_FPS)
                );
    std::chrono::steady_clock::time_point frame_start = std::chrono::steady_clock::now();

    auto worldId = box2d_init();
        

    // Lets textures be non-multiples of 4 in width and height
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

    while (!glfwWindowShouldClose(window)) {


        frame_start = std::chrono::steady_clock::now();

        // Clear screen
        glClear(GL_COLOR_BUFFER_BIT);

        box2d_update(worldId);
        fallingsand_update(material_data,step);

        step++;

        glBindBuffer(GL_ARRAY_BUFFER, instance_vbo);

        box2d_bind();

        glUseProgram(instance_shader_program);
        if (l_zoom != zoom) {
            glUniform1f(zoom_loc,zoom);
        }
        glBindVertexArray(vao);
        box2d_draw();
        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);

        l_zoom = zoom;

        // Update the screen and check for user input
        glfwSwapBuffers(window);
        glfwPollEvents();
        input(window);


        auto frame_end = std::chrono::steady_clock::now();
        auto elapsed = frame_end - frame_start;

        if (elapsed < FRAME_DURATION) {
            auto sleep_time = FRAME_DURATION - elapsed;
            // Sleep n microseconds
            // Use the custom sleep method that picks 
            // windows / linux's sleep function
            u_sleep(sleep_time.count() / 1000);
        }
    }
    // =============== Cleanup =================================

    std::cout << "Cleanup" << std::endl;

    b2DestroyWorld(worldId);
    // Clean up OpenGL resources
    glDeleteBuffers(1, &pixel_vbo);
    glDeleteBuffers(1, &vertex_vbo);
    glDeleteVertexArrays(1, &vao);
    glDeleteProgram(instance_shader_program);

    // Destroy window
    if (window) {
        glfwDestroyWindow(window);
        window = nullptr;
    }

    // Terminate GLFW
    glfwTerminate();

    delete[] colours;
    delete[] material_data;

    clear_textures();

    std::cout << "Exit" << std::endl;


    return 0;
}
