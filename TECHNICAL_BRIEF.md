# Walking Man: technical and presentation brief

## Quick preparation

This project extends Gordon Griesel's supplied X11/GLX/OpenGL framework and the supplied Ken Perlin noise implementation. Its main contribution is a procedural locomotion controller: choose terrain-aware foot contacts, move one foot at a time, and solve the legs with analytic inverse kinematics. The renderer adds repeating grass and a world-fixed directional sun.

Run from the repository root so the executable can find `grass.ppm`:

```bash
make test
make
./project
```

| Control | Action |
|---|---|
| W / S | Move forward / backward along the character's facing direction |
| A / D | Turn left / right, including stepped turns in place |
| Arrow keys | Orbit the camera around the head |
| Shift | Request faster travel |
| R | Reset the character and camera |
| Escape / window close | Exit and release rendering resources |

**Demo sequence:** walk over a hill; stop and show both boots; hold D without W to show alternating pivot steps; hold W+D to show a curved path; orbit the camera to show the grass and differently lit slopes. Rehearse with the actual server/display connection rather than assuming a particular frame rate.

## Five-minute presentation script

Approximately 600 spoken words, intended for about five minutes at a measured pace with short demonstrations. The detailed sections below are preparation notes, not additional material to read aloud.

### 0:00–0:35 — Goal and framework

“My project is a simple procedural walking character on generated terrain. The character uses cylinders for the torso and limbs, spheres for the head and joints, and rigid boots. I extended the supplied OpenGL framework, which handles the Linux window, graphics context, events, and buffer swapping. The main challenge was making the character adapt its steps to uneven ground while keeping its limbs the same length. The animation is computed from the current terrain and controls rather than played from a recorded motion clip.”

### 0:35–1:15 — Terrain

“The terrain is a grid of 128 by 128 cells, with two triangles per cell. I use the supplied two-dimensional Perlin noise implementation to generate each vertex's height. Combining three frequencies adds smaller details to the broader hills. I calculate upward surface normals from neighboring height samples so lighting reveals the slopes. Once generated, the vertices are cached. For foot placement, I interpolate the actual mesh triangles instead of sampling the noise again, so the feet use the surface that is really displayed.”

### 1:15–2:00 — Foot placement and support

“Each foot has a world-space contact position and orientation. During support, that pose stays fixed while the body moves over it. When the other foot takes a step, the controller predicts a landing point, samples its height and slope, and raises the moving foot along a smooth arc. It also checks the boot's footprint during the swing, since an obstacle could lie between the endpoints. A new swing is allowed only when the partner foot is planted. That rule prevents the hopping problem I initially encountered.”

### 2:00–3:10 — Inverse kinematics

“Once the hip and target ankle are known, inverse kinematics determines the knee. A leg forms a triangle whose two bone lengths are fixed. I use the law of cosines to find how far the knee projects along the line from hip to ankle, then Pythagoras gives its perpendicular offset. The two endpoints alone leave many possible knee positions, so I provide a bend direction aligned with the foot. That selects a forward-bending solution and avoids spinning the knee with the torso. I also adjust pelvis height to stay within both legs' reach. If a request is impossible, the solver clamps it rather than stretching a bone or producing invalid numbers.”

### 3:10–4:00 — Turning

“Turning is part of the stepping controller. A and D request body rotation, but the hips cannot turn indefinitely over stationary feet. In-place turns move the feet along opposing arcs, one after the other: on a right turn, the left foot steps forward and the right steps backward. For a walking turn, I predict a curved body path and place each foot relative to that future body frame. This naturally gives the outside foot a longer path. The camera separately follows the head and can orbit without changing the movement direction.”

### 4:00–4:40 — Texture and lighting

“The grass is a repeating color texture. Its coordinates come from world X and Z, so its scale is consistent across the terrain. Mipmaps reduce distant texture shimmering. Lighting uses a warm directional sun and cooler ambient fill. A directional light has a fourth coordinate of zero, so it represents parallel incoming light without distance attenuation. I supply its direction after setting the camera view, keeping the sun fixed in the world as the camera moves. The terrain is nearly matte, while the character has a restrained specular highlight.”

### 4:40–5:00 — Validation and limits

“The automated tests check support contacts, fixed bone lengths, clearance, turns, and rapid control changes at several frame rates. This remains a simplified kinematic demonstration: it does not simulate balance, muscles, or cast shadows. The next improvements would be more advanced contact handling and a smoother weight-transfer model.”

## Architecture and one-frame execution

All project files remain in one directory. The Makefile compiles and links the application in one command, leaving no persistent `.o` or `.d` files.

| File | Responsibility |
|---|---|
| `project.cpp` | Initialize, process events, poll controls, measure elapsed time, update, render, present, clean up |
| `Framework.h/.cpp` | Supplied image/window abstractions, global display/light parameters, initial OpenGL state, event hooks |
| `Scene.h/.cpp` | Terrain cache and sampling, grass upload, orbit camera, movement input, rendering passes |
| `Character.h/.cpp` | Contact scheduling, walking/pivot prediction, support locking, pelvis reach, solved skeleton, model drawing |
| `Math.h/.cpp` | `Vec3` operations and the analytic `SolveTwoBoneIK` routine |
| `perlin.cpp` | Supplied gradient-noise implementation and its lookup tables |
| `fonts.h`, `libggfonts.a` | Supplied text declarations and compiled font implementation |
| `IKTests.cpp` | Numerical solver and locomotion regressions |
| `grass.ppm` | Native RGB grass albedo uploaded at scene initialization |

A frame follows this order:

1. Drain X11 events, update viewport dimensions, and recognize exit requests.
2. Poll held keys only while the window has focus; form a `Controls` snapshot.
3. Measure seconds with `steady_clock`; cap the update step at 0.05 seconds.
4. Update orbit angles and propose root travel. Slope reduces the requested travel speed.
5. In `Character::Update`, limit body yaw, constrain reach, and schedule/replan only the airborne foot.
6. Advance the swing, fit its footprint above the ground, and commit a planted contact on touchdown.
7. Intersect pelvis-height limits, solve both legs, and calculate the arms and head.
8. Render perspective terrain and character with lighting, then draw a 2D text overlay and swap buffers.

The time cap prevents a long stall from becoming one enormous motion step. It intentionally discards excess elapsed time rather than attempting full physical catch-up.

## Terrain mathematics

The grid spans -64 to +64 world units on X and Z, with 129 vertices per axis: **16,641 unique positions** and **32,768 triangles**. Rendering uses one triangle strip per row; shared positions are submitted again by immediate mode rather than stored in an indexed GPU buffer.

Conceptually, elevation is:

\[
h(x,z)=10\left[N(p)+0.35N(2p)+0.12N(4p)\right],\qquad
p=(0.045x+37.25,\;0.045z+61.75).
\]

This is a three-layer fractal-style combination of coherent gradient noise, not three unrelated random heights per vertex. Fractional offsets and small sampling increments avoid repeatedly selecting lattice points where gradient noise can be zero.

For a height field `y=h(x,z)`, an upward normal is proportional to:

\[
\mathbf n=(-\partial h/\partial x,\;1,\;-\partial h/\partial z).
\]

The code estimates the derivatives by central differences and normalizes the result. These smooth vertex normals affect lighting; contact height still comes from the flat triangles.

For cell-local coordinates `fx,fz`, the strip diagonal connects `(1,0)` to `(0,1)`. If `fx+fz <= 1`, height is:

\[
y=h_{00}+f_x(h_{10}-h_{00})+f_z(h_{01}-h_{00}).
\]

The other half uses the corresponding weights from `h11`. This query is constant-time and matches the rendered triangle planes. The continuous noise function between vertices would generally give a slightly different surface.

## Contacts, swing motion, and turns

A contact stores a sole origin, upward normal, and heading, all in world space. `FootBasis` projects the heading into the tangent plane and obtains orthonormal right/forward axes with cross products. The rigid boot is drawn in this frame.

`FitSole` checks an **81-point footprint**. For an offset `o` from the sole origin, clearance requires `soleY >= ground(x+o.x,z+o.z) + margin - o.y`. Taking the maximum required height fits the heel, toe and interior samples. This is sampled collision avoidance with a small margin, not an exact continuous mesh/box collision algorithm.

Walking steps predict future body translation and heading. Each foot's side offset is transformed into that future frame, giving different paths on the inside and outside of a turn. For intuition, with forward speed `v`, angular speed `omega`, and half-stance width `r`, the tangential speeds are approximately `v+r*omega` for the outside foot and `v-r*omega` for the inside foot. The implementation predicts the curved root path directly.

In-place pivot steps interpolate angle and radius around a saved root center. Foot-start functions reject requests when the other foot is airborne. Mode changes redirect the current swing rather than launching its partner. Touchdown updates `nextFoot`, preserving alternating support.

With normalized swing time `u`, horizontal interpolation uses smoothstep:

\[
t(u)=u^2(3-2u).
\]

The vertical arch uses:

\[
a(u)=16u^2(1-u)^2.
\]

Both have zero derivatives at their endpoints. The arch peaks at one, so clearance scales it directly. The code also fits the moving boot at intermediate positions and raises it if needed; this correction can change the ideal polynomial path over uneven ground.

The body/foot heading difference is limited to about **20 degrees**. Knee bend hints follow the foot's heading, allowing relative yaw mainly at the hip instead of corkscrewing the knee under a planted boot. This is a practical anatomical constraint, not a complete joint-limit or muscle model.

## Analytic two-bone IK derivation

Let hip/root be `H`, requested ankle be `T`, and the two segment lengths be `L1,L2` (both 0.82 for the legs). Define:

\[
\mathbf d=T-H,\quad D=\|\mathbf d\|,\quad \hat{\mathbf e}=\mathbf d/D.
\]

1. Clamp `D` inside `|L1-L2|` and `L1+L2`, with small margins. This enforces the triangle inequality and avoids completely straight/folded singularities. A zero-length target gets a deterministic downward axis.
2. Project bend hint `b` perpendicular to the baseline:

\[
\hat{\mathbf q}=\operatorname{normalize}(\mathbf b-\hat{\mathbf e}(\mathbf b\cdot\hat{\mathbf e})).
\]

If the hint is parallel to the baseline, use a nonparallel fallback and project that instead.

3. The law of cosines gives the knee's coordinate along the baseline:

\[
s=\frac{L_1^2-L_2^2+D^2}{2D}.
\]

4. Pythagoras gives its perpendicular coordinate:

\[
r=\sqrt{\max(0,L_1^2-s^2)}.
\]

5. Reconstruct the knee and reached ankle:

\[
K=H+s\hat{\mathbf e}+r\hat{\mathbf q},\qquad A=H+D\hat{\mathbf e}.
\]

Returning `A` as well as `K` is important for unreachable inputs: using the original impossible target after clamping would stretch the second segment.

The pelvis is shared by both legs. If a hip/ankle pair has horizontal separation `rho` and maximum allowed leg reach `R`, its remaining vertical reach is `sqrt(max(0,R^2-rho^2))`. Each ankle imposes an upper pelvis-Y bound; a lower bound keeps the hips above the ankles. The controller intersects the two intervals, eases toward a comfortable height, then clamps to reach. On extreme infeasible terrain the analytic solver still clamps individual requests rather than generating invalid numbers.

**FK versus IK:** arm poses are forward kinematics—angles and lengths produce elbows/hands. The legs use inverse kinematics—desired endpoints and lengths produce knees. This project computes joint positions, then renders cylinders between them; it does not require a skinned mesh or animation skeleton imported from a modeling program.

## Rendering, grass, and lighting

`grass.ppm` is a 256x256, 8-bit-per-channel binary P6 RGB image. The native loader validates its shipped header and pixel count and uploads it once; this avoids runtime image-converter dependencies. It supports this asset format rather than arbitrary PPM comments or other image formats. The legacy `Image` class remains part of the framework but is not used for terrain loading.

Texture coordinates are:

\[
u=x/4,\qquad v=z/4.
\]

`GL_REPEAT` repeats both coordinates, including negative ones, so one tile covers four horizontal world units. This planar mapping can stretch along steep slopes; it does not create additional grass geometry. `GL_LINEAR` handles magnification and `GL_LINEAR_MIPMAP_LINEAR` blends within/between mip levels for minification. A 256-square texture has nine levels down to 1x1.

The fixed-function lighting setup has:

- Sun direction **(-0.45, 0.85, 0.35, 0)**, interpreted as a vector toward a source at infinity.
- Warm diffuse light, modest specular light, and cooler ambient fill.
- `GL_COLOR_MATERIAL` mapping vertex colors to ambient/diffuse material response.
- A nearly matte grass material and a restrained character highlight.
- `GL_SMOOTH`, meaning lighting is evaluated at vertices and interpolated across faces: conventional Gouraud-style shading, not per-fragment normal interpolation.

A simplified diffuse contribution is proportional to `max(0, n dot l)`. Ambient keeps unlit sides visible; specular adds view-dependent highlights according to material shininess. `GL_MODULATE` multiplies the grass albedo by the lit/interpolated material color.

The light direction is submitted **after** `gluLookAt` each frame. OpenGL transforms light parameters at submission time. Applying the same view transform to the light and the geometry keeps their world-space relationship constant as the camera orbits. A directional vector has `w=0`, so view translation does not move the sun.

The character pass disables terrain texturing. The final HUD switches to an orthographic projection, disables lighting/depth testing and enables font textures. Texture and quadric resources are released before the window/context connection closes.

## Likely questions and concise answers

**Why OpenGL rather than ray tracing?** The project needs continuous user input and interactive geometry updates, and the course supplied an appropriate OpenGL framework.

**Did you implement Perlin noise from scratch?** No. I used the supplied Ken Perlin implementation. I implemented the terrain sampling/mesh integration and the character/controller extensions around the supplied course framework.

**Why is this procedural animation?** Current controls, terrain contacts and constraints generate the motion at runtime; it is not a fixed prerecorded sequence of joint poses.

**Why not just move each foot to the terrain height every frame?** That would drag the support foot with the body. A planted contact must remain fixed in world space until liftoff.

**How do you prevent both feet lifting?** Every step-start routine rejects the request if its partner is swinging. The scheduler waits for touchdown, and tests enforce support before liftoff and on every checked frame.

**What chooses which way the knee bends?** A foot-aligned bend hint selects a point on the otherwise ambiguous knee circle around the hip-to-ankle line.

**Is IK iterative?** Not for these two-link legs. The closed-form triangle solution uses the law of cosines; contact planning and root constraints are separate tasks. Root-disk projection uses a few passes, but that is not the leg IK solver.

**What happens when the target is unreachable?** Root/pelvis constraints try to keep contacts feasible. The solver finally clamps reach to preserve segment lengths and finite results; extreme terrain is still a limitation.

**Why move the pelvis?** Both legs share the torso. Adjusting only the knees cannot make two incompatible hip-to-foot distances reachable.

**How does a stationary turn work?** Feet step on opposing arcs around the root, one at a time. Body yaw is limited by the current foot headings until the steps create room to turn further.

**Why does the outside foot travel farther?** Its lateral offset follows a larger-radius arc around the turning body's center of curvature.

**Why interpolate triangles rather than the noise?** The visible mesh is piecewise planar. Noise evaluated between vertices is not exactly that same surface.

**Does the grass change terrain height or foot contact?** No. It is only a color texture. Geometry and the cached height queries remain unchanged.

**Why mipmaps?** A distant pixel covers many texture pixels. Smaller prefiltered mip levels reduce aliasing and shimmering compared with repeatedly sampling only the full-resolution image.

**How is a directional light different from a point light?** Directional rays are parallel and have no distance attenuation; a finite point source's direction varies across the scene. In the OpenGL light vector, zero versus nonzero `w` distinguishes them.

**Are the dark sides cast shadows?** No. They are normal-dependent shading. There is no shadow map, ray-traced visibility, ambient occlusion or terrain self-shadowing here.

**Is the character physically balanced?** No. Contact scheduling and IK are kinematic constraints; there is no center-of-mass, force, muscle or rigid-body balance simulation.

**What does `CHARACTER_HEADLESS` mean?** `make test` supplies `-DCHARACTER_HEADLESS` to the compiler, excluding graphics code from the numerical test executable. Normal `make` leaves it undefined and includes rendering.

**How do you test it?** `IKTests.cpp` exercises solver singularities/unreachable targets, bone lengths, support locking, sole clearance, pivots, curved strides, stops and rapid input changes at 30/60/144 simulated updates per second. Offscreen rendering checks the graphics integration; interactive behavior must also be tried on the actual X11 server.

**What is expensive each frame?** The legacy immediate-mode terrain submits O(grid-size squared) vertices. Height queries are O(1) on cached triangles, and a fixed-size footprint/leg controller has constant work per character. Larger scenes would benefit from indexed GPU buffers and level of detail.

**What would you improve next?** More exact contact collision, body weight transfer and lean, biomechanical limits, smoother handling of very steep/discontinuous ground, and modern buffered rendering or shadows. These are separate from the completed course demonstration.

## Validation of the final changes

- `make test`: 38,786 simulated frames plus solver edge cases passed.
- The same suite passed with AddressSanitizer and UndefinedBehaviorSanitizer (leak detection disabled in the restricted test environment).
- Real Mesa OpenGL/GLU rendering in an offscreen EGL context loaded the shipped grass asset and rendered standing/walking views. Checks confirmed nine mip levels, repeating wrap, trilinear minification, a world-fixed sun at three camera angles, texture deletion, and no OpenGL errors.
- The full interactive X11 executable must still be tried on Odin: this verification environment has runtime graphics libraries but lacks the X11/OpenGL development headers needed for the complete windowed build.

## Source-reading order

1. `project.cpp::main` and `Scene.cpp::physics`: understand the frame/update inputs.
2. `Scene.cpp::ground_height`: understand the surface contacts must match.
3. `Character.cpp::Update`, `BeginStep`, `BeginPivot`, `AdvanceSteps`: follow the contact state machine.
4. `Character.cpp::UpdatePose` and `Math.cpp::SolveTwoBoneIK`: follow pelvis reach and triangle geometry.
5. `Scene.cpp::init_terrain_texture`, `render`, and `Framework.cpp::init_opengl`: follow texture/light state and draw passes.
6. `IKTests.cpp`: see the invariants the implementation checks.

Every named function definition has a documentation block covering its purpose, parameters, results/effects and relevant preconditions. Header comments provide quick API discovery. The compiled `libggfonts.a` cannot be internally annotated because its source was not supplied; its declarations are documented in `fonts.h`.

## Texture provenance

The grass asset was created with the built-in image-generation tool, then converted/downsampled to native 256x256 P6 RGB for this renderer. It is stored as `grass.ppm` in the repository; the original generated image is not required to run the project.

Generation prompt:

> Use case: photorealistic-natural. Asset type: square seamless tileable diffuse/albedo grass texture for a simple OpenGL terrain. Generate a straight-down orthographic material swatch filling the entire square, dense short meadow grass blades, restrained natural medium olive and fresh green variation, occasional fine dry straw but predominantly green. Seamless repeating edges horizontally and vertically are essential. Even neutral diffuse illumination, no baked directional shadows, no highlights, no vignetting, no large patches or obvious landmarks, no flowers, rocks, soil holes, perspective, text, border, watermark, or objects. Fine consistent grass detail at one uniform scale. This is a reusable repeating base-color game texture, not a landscape photograph.
