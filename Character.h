#ifndef CHARACTER_H
#define CHARACTER_H

#include "Math.h"

struct GLUquadric;

// World-space joint positions and boot axes consumed by the renderer.
struct CharacterPose {
    Vec3 pelvis;
    Vec3 head;
    Vec3 hips[2];
    Vec3 knees[2];
    Vec3 ankles[2];
    Vec3 shoulders[2];
    Vec3 elbows[2];
    Vec3 hands[2];
    Vec3 footRight[2];
    Vec3 footUp[2];
    Vec3 footForward[2];
    bool footPlanted[2] = { true, true };
};

class Character {
public:
    Vec3 position; // Proposed root position, corrected for terrain/reach in Update.
    float yaw = 0.0f; // Current body heading in radians; turn through Update.

    /// Default-initialize an inactive character; call Reset()/Update() before using its pose.
    Character() = default;
    /// Disable copying; the character owns its graphics handle and independent gait state.
    Character(const Character&) = delete;
    /// Disable copying; the character owns its graphics handle and independent gait state.
    Character& operator=(const Character&) = delete;

    /// Allocate the reusable GLU quadric used to draw every cylinder and sphere. A headless test
    /// build performs no allocation.
    void InitGraphics();
    /// Release the character's GLU quadric and clear its handle. Repeated calls are safe, and the
    /// headless build has no graphics resource to free.
    void CleanupGraphics();
    /// Reset root position, heading, gait phase, stepping state and cached pose. Graphics ownership
    /// is retained; the next Update() samples new starting contacts from the ground callback.
    void Reset();
    using GroundHeight = float (*)(float x, float z);
    // Scene supplies translation; turnRate is the requested body rotation in
    // radians/second. The feet may limit the actual rotation until a step lands.
    /// Run one locomotion update: initialize contacts, constrain yaw/root reach, schedule or replan
    /// one swing, check clearance, smooth the gait blend and solve the complete pose. The proposed
    /// root may be corrected; its final Y is sampled from terrain.
    void Update(float dt, float distanceMoved, GroundHeight ground, float turnRate = 0.0f);
    /// Render the current solved character using colored cylinders, spheres and boots. This changes
    /// drawing/material color state but does not advance the simulation.
    void Draw() const;

    /// Compute the body-facing unit vector in the horizontal X/Z plane. Zero yaw faces -Z; positive
    /// yaw turns toward +X.
    Vec3 Forward() const;
    /// Compute the horizontal unit vector to the body's right, perpendicular to Forward().
    Vec3 Right() const;
    /// Expose the most recently solved world-space skeleton and boot frames without copying or
    /// granting mutation.
    const CharacterPose& Pose() const;

private:
    // A contact is a rigid sole pose. Once planted, all three fields stay fixed
    // in WORLD space, even as the pelvis moves above the support foot.
    struct FootContact {
        Vec3 sole;
        Vec3 up = Vec3(0, 1, 0);
        float yaw = 0.0f;
    };
    // At most one FootState may be swinging. The other is the world-space
    // support contact, including during pivots and movement-mode transitions.
    struct FootState {
        FootContact contact;
        FootContact start;
        FootContact landing;
        Vec3 pivotCenter;
        bool pivot = false;
        float progress = 0.0f; // Normalized swing time, from liftoff (0) to landing (1).
        float duration = 0.24f; // Seconds, independent of frame rate.
        float clearance = 0.22f; // Height of the swing arch in world units.
        bool swinging = false;
    };

    CharacterPose pose;
    FootState feet[2];
    Vec3 previousPosition;
    bool feetInitialized = false;
    bool wasMoving = false;
    bool wasPivoting = false;
    float previousTurnRate = 0.0f;
    float requestedTurnRate = 0.0f;
    int nextFoot = 0;
    float pelvisY = 0.0f;
    float walkPhase = 0.0f;
    float walkBlend = 0.0f;
    GLUquadric *quadric = nullptr;

    /// Intersect both legs' reachable pelvis-height intervals, ease/clamp pelvis Y and solve each
    /// hip-knee-ankle triangle in that foot's bend plane. Populate boot frames, head position and
    /// opposing forward-kinematic arm poses.
    void UpdatePose(float dt);
    /// Create the two initial world-space contacts, seed root/pelvis history and mark the contacts
    /// initialized. This is used only on the first update after construction/reset; later
    /// placements require a swing.
    void InitializeFeet(GroundHeight ground);
    /// Project the proposed root X/Z into the reachable horizontal disks of the support feet.
    /// Several passes account for two simultaneous supports without dragging their contacts; world
    /// Y is updated by the caller.
    void ConstrainRoot();
    /// Check whether a foot has an unfinished swing. The step-start guards ensure that at most one
    /// can be airborne.
    bool FeetSwinging() const;
    /// Integrate requested body yaw at a bounded rate and intersect both feet's allowed hip-heading
    /// intervals. Turning pauses when necessary until a step relieves excessive hip/foot twist.
    void TurnHips(float dt);
    /// Clamp a proposed contact heading so both feet still admit a common pelvis heading within the
    /// twist limits. Wrapping is handled relative to the other foot.
    float LimitLandingHeading(int index, float heading) const;
    /// Plan one walking or settling swing from the foot's CURRENT world pose to a terrain-fitted
    /// future contact. Curved root prediction yields different inside/outside strides; slope
    /// changes the step length and duration.
    void BeginStep(int index, const Vec3& velocity, GroundHeight ground);
    /// Plan one foot's turning arc around the stationary root while its partner remains planted.
    /// Left/right contacts take opposing arcs on successive steps, with the landing heading
    /// restricted by hip reach.
    void BeginPivot(int index, GroundHeight ground);
    /// Advance the active swing using smoothstep horizontal interpolation and a quartic lift arc.
    /// Pivot paths interpolate angle/radius; the whole tilted sole is clearance-checked before
    /// touchdown commits the contact and alternates nextFoot.
    void AdvanceSteps(float dt, GroundHeight ground);
    /// Build a candidate contact at an X/Z location and heading. Central height differences
    /// estimate the upward normal; FitSole() then positions the rigid sole above the sampled
    /// footprint.
    FootContact SampleFoot(const Vec3& location, float heading, GroundHeight ground) const;
    /// Construct a right-handed orthonormal boot frame by projecting its heading onto the plane
    /// perpendicular to its surface normal. Writes the right and forward output vectors.
    static void FootBasis(const FootContact& contact, Vec3& right, Vec3& forward);
    /// Set only the sole's world Y to clear a 9x9 sampled footprint plus a small safety margin. The
    /// rigid boot keeps its X/Z location and orientation; interior samples catch terrain edges
    /// beneath the toe and heel.
    static void FitSole(FootContact& contact, GroundHeight ground);
    /// Draw a joint/head sphere at a world-space center using the shared quadric. Push/pop keeps
    /// its translation local to this draw call.
    void DrawSphere(const Vec3& center, float radius) const;
    /// Join two world-space joints with a cylinder: translate to its start and rotate GLU's local
    /// +Z axis toward its end. Skip negligible lengths; adjacent joint spheres cover the uncapped
    /// cylinder ends.
    void DrawBone(const Vec3& start, const Vec3& end, float radius) const;
    /// Draw a closed rigid boot box in its solved right/up/forward frame, including heel, toe,
    /// sides and sole normals. Terrain fitting has already happened in the pose calculation.
    void DrawBoot(int index) const;
};

#endif




