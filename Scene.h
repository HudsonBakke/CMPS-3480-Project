#ifndef SCENE_H
#define SCENE_H

struct Controls {
    float moveForward = 0.0f;
    float turn = 0.0f; // A/D turn the character; arrows control only the camera.
    float orbitHorizontal = 0.0f;
    float orbitVertical = 0.0f;
    bool fast = false;
    bool reset = false;
};

/// Build the terrain cache, upload the grass texture, allocate character drawing resources and
/// establish the initial pose/camera.
void init_scene(void);
/// Release the character quadric and grass texture before the OpenGL context is destroyed; clear
/// the texture handle so repeated cleanup is safe.
void cleanup_scene(void);
/// Apply reset/input, integrate camera orbit and proposed character travel, slow movement on
/// slopes, constrain map boundaries and invoke terrain-aware character stepping/IK.
void physics(float dt, const Controls& controls);
/// Draw a complete frame: perspective and head-following view, world-fixed sun, textured terrain,
/// colored character, then a depth-independent orthographic text overlay. Does not advance
/// simulation time.
void render(int width, int height, const float lightPosition[4]);

#endif


