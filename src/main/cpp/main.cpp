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

    #ifdef __linux__
    glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
    #endif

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

    load_materials();

    GLuint instance_shader_program = load_shader("instance.vert", "instance.frag");

    glUseProgram(instance_shader_program);

    // Sends the material - colour data from materials.json to the shader
    GLint colours_loc = glGetUniformLocation(instance_shader_program, "colours");
    if (colours_loc == -1) {
        fprintf(stderr, "Warning: 'colours' uniform not found in shader\n");
    } else {
        glUniform1fv(colours_loc, 256 * 3, get_material_colours());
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
    GLint camera_loc = glGetUniformLocation(instance_shader_program, "uCamera");
    if (camera_loc == -1) {
        fprintf(stderr, "Warning: 'uCamera' uniform not found in shader\n");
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

    GLuint scene_fbo, scene_tex;
    glGenFramebuffers(1, &scene_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, scene_fbo);

    glGenTextures(1, &scene_tex);
    glBindTexture(GL_TEXTURE_2D, scene_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, WORLD_WIDTH, WORLD_HEIGHT, 0,
            GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
            GL_TEXTURE_2D, scene_tex, 0);

    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cerr << "Scene FBO incomplete\n";
        return -1;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);


    GLuint post_program = load_shader("post.vert", "post.frag");
    glUseProgram(post_program);
    GLint post_tex_loc  = glGetUniformLocation(post_program, "uSceneTex");
    GLint post_zoom_loc  = glGetUniformLocation(post_program, "uZoom");
    GLint post_fbo_loc  = glGetUniformLocation(post_program, "uFboSize");
    if (post_tex_loc == -1) std::cerr << "Warning: uSceneTex missing\n";
    if (post_fbo_loc == -1) std::cerr << "Warning: uFboSize missing\n";
    if (post_zoom_loc == -1) std::cerr << "Warning: uZoom missing\n";
    glUniform1i(post_tex_loc, 0);                       // sampler -> unit 0
    glUniform2f(post_fbo_loc, WORLD_WIDTH, WORLD_HEIGHT);
    glUniform1f(post_zoom_loc, zoom);

    float fs_quad[] = {
        // pos        // uv
        -1.0f, -1.0f, 0.0f, 0.0f,
        1.0f, -1.0f, 1.0f, 0.0f,
        1.0f,  1.0f, 1.0f, 1.0f,
        -1.0f, -1.0f, 0.0f, 0.0f,
        1.0f,  1.0f, 1.0f, 1.0f,
        -1.0f,  1.0f, 0.0f, 1.0f,
    };
    GLuint fs_vao, fs_vbo;
    glGenVertexArrays(1, &fs_vao);
    glGenBuffers(1, &fs_vbo);
    glBindVertexArray(fs_vao);
    glBindBuffer(GL_ARRAY_BUFFER, fs_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(fs_quad), fs_quad, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4*sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4*sizeof(float), (void*)(2*sizeof(float)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);

    glUseProgram(instance_shader_program);
    GLint fbo_size_loc = glGetUniformLocation(instance_shader_program, "uFboSize");
    if (fbo_size_loc == -1) std::cerr << "Warning: uFboSize missing in instance.vert\n";
    else glUniform2f(fbo_size_loc, WORLD_WIDTH, WORLD_HEIGHT);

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
        float dt = (std::chrono::steady_clock::now() - frame_start).count() / 1000000000.0;
        frame_start = std::chrono::steady_clock::now();

        if (dt > 2.0f/TARGET_FPS) {
            // std::cout << dt << " is too long for " << 2.0f/TARGET_FPS << "\n";
            dt = 2.0f/TARGET_FPS;
        }

        glUseProgram(instance_shader_program);
        // ----- Pass 1: render scene into the FBO -----
        glBindFramebuffer(GL_FRAMEBUFFER, scene_fbo);
        glViewport(0, 0, WORLD_WIDTH, WORLD_HEIGHT);
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);

        box2d_update(worldId, camera_loc);  
        // Return dt in seconds
        fallingsand_update(step,dt);
        step++;

        glBindBuffer(GL_ARRAY_BUFFER, instance_vbo);
        box2d_bind();

        if (l_zoom != zoom) {
            glUniform1f(zoom_loc, zoom);
            glUniform1f(post_zoom_loc, zoom);
        }
        glBindVertexArray(vao);
        box2d_draw();
        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        l_zoom = zoom;

        // ----- Pass 2: post-process scene_tex to the default framebuffer -----
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        int fbw, fbh;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        glViewport(0, 0, fbw, fbh);
        glClear(GL_COLOR_BUFFER_BIT);

        glUseProgram(post_program);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, scene_tex);
        glBindVertexArray(fs_vao);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        glBindVertexArray(0);
        glBindTexture(GL_TEXTURE_2D, 0);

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

    glDeleteFramebuffers(1, &scene_fbo);
    glDeleteTextures(1, &scene_tex);
    glDeleteBuffers(1, &fs_vbo);
    glDeleteVertexArrays(1, &fs_vao);
    glDeleteProgram(post_program);
    // Destroy window
    if (window) {
        glfwDestroyWindow(window);
        window = nullptr;
    }

    // Terminate GLFW
    glfwTerminate();


    clear_textures();

    std::cout << "Exit" << std::endl;


    return 0;
}
