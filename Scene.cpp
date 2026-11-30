#include "Scene.h"
#include "Character.h"
#include "Math.h"
#include "fonts.h"

#include <GL/gl.h>
#include <GL/glu.h>
#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

/// Evaluate the supplied 2D gradient noise implementation in perlin.cpp.
float noise2(float vec[2]);

namespace {
constexpr float PI = 3.14159265358979323846f;

// The terrain covers 128 x 128 world units, centered on the origin.
constexpr int TERRAIN_CELLS = 128;
constexpr float TERRAIN_SPACING = 1.0f;
constexpr float TERRAIN_FREQUENCY = 0.045f;
constexpr float TERRAIN_HEIGHT = 10.0f;
constexpr float GRASS_TILE_SIZE = 4.0f;
GLuint terrainTexture = 0;

struct TerrainVertex {
    Vec3 position;
    Vec3 normal;
};

TerrainVertex terrain[TERRAIN_CELLS + 1][TERRAIN_CELLS + 1];

/**
 * Load the shipped grass.ppm P6 RGB asset, upload it as a repeating OpenGL texture and build a
 * complete mipmap pyramid. Free the temporary CPU buffer on return.
 * @pre A current OpenGL context and a working directory containing grass.ppm are required. The
 * shipped P6 header has no comments; dimensions must be at most 4096 and max value 255.
 * @note Malformed/missing data or a GLU mipmap error prints an actionable message and exits.
 */
void init_terrain_texture()
{
    // The supplied asset is native binary P6 RGB, avoiding an image-converter
    // process or an extra image-decoding library at runtime.
    std::ifstream file("grass.ppm", std::ios::binary);
    std::string magic;
    int width = 0, height = 0, maximum = 0;
    file >> magic >> width >> height >> maximum;
    char separator = 0;
    file.get(separator);
    if (separator == '\r' && file.peek() == '\n')
        file.get();
    if (!file || magic != "P6" || maximum != 255 || width <= 0 || height <= 0 ||
        width > 4096 || height > 4096 || !std::isspace(static_cast<unsigned char>(separator))) {
        std::fprintf(stderr, "Cannot read grass.ppm (expected P6, 8-bit RGB). Run from the project folder.\n");
        std::exit(EXIT_FAILURE);
    }
    std::vector<unsigned char> pixels(static_cast<size_t>(width) * height * 3);
    file.read(reinterpret_cast<char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
    if (!file) {
        std::fprintf(stderr, "grass.ppm has incomplete pixel data.\n");
        std::exit(EXIT_FAILURE);
    }
    glGenTextures(1, &terrainTexture);
    glBindTexture(GL_TEXTURE_2D, terrainTexture);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    // GLU builds all smaller resolutions. Trilinear minification blends their
    // samples as the camera moves, reducing distant texture aliasing.
    int error = gluBuild2DMipmaps(GL_TEXTURE_2D, GL_RGB, width, height,
                                 GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
    glBindTexture(GL_TEXTURE_2D, 0);
    if (error != 0) {
        std::fprintf(stderr, "Could not build grass texture mipmaps (GLU error %d).\n", error);
        std::exit(EXIT_FAILURE);
    }
}

/**
 * Generate uncached world-space elevation by combining three samples of the supplied 2D Perlin
 * implementation. Frequency doubles and amplitude falls across layers, adding smaller features to
 * broad hills.
 *
 * @param x World-space horizontal X sample coordinate.
 * @param z World-space horizontal Z sample coordinate.
 * @return Noise-derived world-space Y; terrain generation caches it at grid vertices.
 */
float terrain_height(float x, float z)
{
    // Noninteger offsets keep the grid away from noise lattice coincidences.
    float sample[2] = {
        x * TERRAIN_FREQUENCY + 37.25f,
        z * TERRAIN_FREQUENCY + 61.75f
    };
    float height = noise2(sample);
    sample[0] *= 2.0f;
    sample[1] *= 2.0f;
    height += 0.35f * noise2(sample);
    sample[0] *= 2.0f;
    sample[1] *= 2.0f;
    height += 0.12f * noise2(sample);
    return height * TERRAIN_HEIGHT;
}

/**
 * Generate the fixed 129x129 terrain vertex grid once, sampling layered noise for elevation and
 * central differences for upward unit normals. This cache supports both rendering and height
 * queries.
 */
void init_terrain(void)
{
    for (int z = 0; z <= TERRAIN_CELLS; ++z) {
        for (int x = 0; x <= TERRAIN_CELLS; ++x) {
            float wx = (x - TERRAIN_CELLS / 2) * TERRAIN_SPACING;
            float wz = (z - TERRAIN_CELLS / 2) * TERRAIN_SPACING;
            TerrainVertex& vertex = terrain[z][x];
            vertex.position = Vec3(wx, terrain_height(wx, wz), wz);

            // Central differences approximate the surface's upward normal.
            float h = TERRAIN_SPACING;
            vertex.normal = Vec3(
                terrain_height(wx - h, wz) - terrain_height(wx + h, wz),
                2.0f * h,
                terrain_height(wx, wz - h) - terrain_height(wx, wz + h)
            ).Normalized();
        }
    }
}

// Interpolate the actual mesh triangles, rather than resampling the noise.
// fx/fz are the coordinates inside one grid cell. The strip's diagonal joins
// (1,0) to (0,1), so fx+fz selects the triangle. Each return is a barycentric
// weighted height: the character touches the same planes that OpenGL draws.
/**
 * Sample the DISPLAYED triangle mesh by selecting a grid cell/triangle and interpolating its stored
 * heights. Clamp X/Z to the terrain border, ensuring character contacts use rendered geometry
 * rather than a different noise approximation.
 *
 * @param x World-space horizontal X sample coordinate.
 * @param z World-space horizontal Z sample coordinate.
 * @return World-space surface Y at the requested X/Z.
 */
float ground_height(float x, float z)
{
    float gx = x / TERRAIN_SPACING + TERRAIN_CELLS / 2;
    float gz = z / TERRAIN_SPACING + TERRAIN_CELLS / 2;
    gx = std::clamp(gx, 0.0f, float(TERRAIN_CELLS));
    gz = std::clamp(gz, 0.0f, float(TERRAIN_CELLS));
    int ix = std::min(int(gx), TERRAIN_CELLS - 1);
    int iz = std::min(int(gz), TERRAIN_CELLS - 1);
    float fx = gx - ix;
    float fz = gz - iz;
    float h00 = terrain[iz][ix].position.y;
    float h10 = terrain[iz][ix + 1].position.y;
    float h01 = terrain[iz + 1][ix].position.y;
    float h11 = terrain[iz + 1][ix + 1].position.y;
    if (fx + fz <= 1.0f)
        return h00 + fx * (h10 - h00) + fz * (h01 - h00);
    return h11 + (1.0f - fx) * (h01 - h11) +
                 (1.0f - fz) * (h10 - h11);
}

struct OrbitCamera {
    float yaw = 0.0f;
    float elevation = 0.30f;
    float distance = 7.5f;

    /**
     * Compute an orbit-camera eye around the supplied target using yaw/elevation/radius. Raise its
     * Y when needed to stay above nearby terrain; aiming at the target remains render()'s
     * responsibility.
     *
     * @param target World-space head position to orbit around.
     * @return World-space camera eye position.
     */
    Vec3 Position(const Vec3& target) const
    {
        float horizontal = distance * cos(elevation);
        Vec3 eye = target + Vec3(horizontal * sin(yaw),
                                distance * sin(elevation),
                                horizontal * cos(yaw));
        // Keep the view above the mesh when orbiting near rising ground.
        eye.y = std::max(eye.y, ground_height(eye.x, eye.z) + 0.5f);
        return eye;
    }
} camera;

Character man;

/**
 * Reset the character and orbit camera, ground the root at the origin and initialize a
 * terrain-aware standing pose without advancing time. Texture and quadric allocations are retained.
 */
void reset_scene()
{
    man.Reset();
    camera = OrbitCamera();
    man.position.y = ground_height(man.position.x, man.position.z);
    man.Update(0.0f, 0.0f, ground_height);
}

/**
 * Submit a terrain vertex's subtle grayscale elevation tint, repeating world-X/Z texture
 * coordinates, unit normal and world position. Must run inside the terrain triangle-strip
 * glBegin/glEnd pair.
 *
 * @param vertex Cached terrain vertex supplying position and unit normal.
 */
void draw_terrain_vertex(const TerrainVertex& vertex)
{
    float tint = std::max(0.0f, std::min(1.0f,
        0.5f + vertex.position.y / (2.0f * TERRAIN_HEIGHT)));
    // Keep the generated albedo's color; only a small neutral elevation tint
    // modulates it. World X/Z make one tile consistently cover four units.
    float shade = 0.90f + 0.10f * tint;
    glColor3f(shade, shade, shade);
    glTexCoord2f(vertex.position.x / GRASS_TILE_SIZE, vertex.position.z / GRASS_TILE_SIZE);
    glNormal3f(vertex.normal.x, vertex.normal.y, vertex.normal.z);
    glVertex3f(vertex.position.x, vertex.position.y, vertex.position.z);
}

} // namespace

/**
 * Build the terrain cache, upload the grass texture, allocate character drawing resources and
 * establish the initial pose/camera.
 * @pre A current OpenGL context and the grass asset are required.
 */
void init_scene(void)
{
    init_terrain();
    init_terrain_texture();
    man.InitGraphics();
    reset_scene();
}

/**
 * Release the character quadric and grass texture before the OpenGL context is destroyed; clear the
 * texture handle so repeated cleanup is safe.
 */
void cleanup_scene(void)
{
    man.CleanupGraphics();
    if (terrainTexture)
        glDeleteTextures(1, &terrainTexture);
    terrainTexture = 0;
}

/**
 * Apply reset/input, integrate camera orbit and proposed character travel, slow movement on slopes,
 * constrain map boundaries and invoke terrain-aware character stepping/IK.
 * @pre The scene is initialized; main supplies a nonnegative, capped elapsed time.
 *
 * @param dt Elapsed simulation time in seconds; zero is valid for pose initialization.
 * @param controls Current held-input snapshot; movement/turning are separate from camera orbit.
 */
void physics(float dt, const Controls& controls)
{
    if (controls.reset) {
        reset_scene();
        return;
    }

    camera.yaw += controls.orbitHorizontal * 1.2f * dt;
    camera.elevation += controls.orbitVertical * 1.2f * dt;
    camera.elevation = std::clamp(camera.elevation, 0.10f, 1.35f);
    camera.yaw = std::remainder(camera.yaw, 2.0f * PI);

    // Walking direction belongs to the character, independently of the camera.
    // Character::Update integrates A/D turning while its foot planner schedules
    // the required contacts; changing view direction never snaps the body yaw.
    Vec3 movement = man.Forward() * controls.moveForward;
    movement.Normalize();

    Vec3 previous = man.position;
    float speed = controls.fast ? 6.0f : 3.0f;
    // Move more cautiously on slopes; the foot planner also shortens its steps.
    float sampleDistance = 0.5f;
    Vec3 ahead = man.position + movement * sampleDistance;
    float slope = (ground_height(ahead.x, ahead.z) - ground_height(man.position.x, man.position.z)) / sampleDistance;
    speed /= 1.0f + 0.65f * std::max(0.0f, slope) + 0.25f * std::abs(slope);
    man.position = man.position + movement * (speed * dt);
    // Leave enough margin for an anticipated step plus the boot's toe/heel.
    float edge = TERRAIN_CELLS * TERRAIN_SPACING * 0.5f - 1.5f;
    man.position.x = std::clamp(man.position.x, -edge, edge);
    man.position.z = std::clamp(man.position.z, -edge, edge);
    Vec3 step(man.position.x - previous.x, 0.0f, man.position.z - previous.z);

    // The root follows the mesh; Character plans terrain contacts and solves leg IK.
    man.position.y = ground_height(man.position.x, man.position.z);
    man.Update(dt, step.Length(), ground_height, controls.turn * 1.6f);
}

/**
 * Draw a complete frame: perspective and head-following view, world-fixed sun, textured terrain,
 * colored character, then a depth-independent orthographic text overlay. Does not advance
 * simulation time.
 * @pre Scene and fonts are initialized and an OpenGL context is current.
 *
 * @param width Client width in pixels.
 * @param height Client height in pixels.
 * @param lightPosition Four-component world-space light direction; w=0 denotes the directional sun.
 */
void render(int width, int height, const float lightPosition[4])
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_TEXTURE_2D);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(60.0, (double)width / std::max(1, height), 0.1, 500.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    Vec3 target = man.Pose().head;
    Vec3 eye = camera.Position(target);
    gluLookAt(eye.x, eye.y, eye.z,
              target.x, target.y, target.z, 0.0, 1.0, 0.0);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_LIGHTING);
    // OpenGL transforms a light when glLightfv is called. Supplying the world
    // direction AFTER the view matrix keeps the sun fixed as the camera orbits.
    glLightfv(GL_LIGHT0, GL_POSITION, lightPosition);

    const GLfloat grassSpecular[] = { 0.02f, 0.02f, 0.02f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, grassSpecular);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 8.0f);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, terrainTexture);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    for (int z = 0; z < TERRAIN_CELLS; ++z) {
        glBegin(GL_TRIANGLE_STRIP);
        for (int x = 0; x <= TERRAIN_CELLS; ++x) {
            draw_terrain_vertex(terrain[z][x]);
            draw_terrain_vertex(terrain[z + 1][x]);
        }
        glEnd();
    }

    // The character uses its existing vertex colors, with a restrained highlight.
    // Texture state must be disabled here or the grass would also color the man.
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
    const GLfloat characterSpecular[] = { 0.24f, 0.22f, 0.18f, 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, characterSpecular);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 24.0f);
    man.Draw();

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, 0, height, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_TEXTURE_2D);

    Rect r = {};
    r.left = 10;
    r.bot = height - 20;
    ggprint(&r, 12, 18, 0x00ffffff, "W/S: walk | A/D: turn | Arrows: orbit camera");
    ggprint(&r, 12, 18, 0x00ffffff, "Shift: faster | R: reset | Esc: quit");
    ggprint(&r, 12, 18, 0x00ffffff, "Man: %.1f, %.1f, %.1f",
            man.position.x, man.position.y, man.position.z);
}



