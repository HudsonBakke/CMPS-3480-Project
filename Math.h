#ifndef MATH_H
#define MATH_H

struct Vec3 {
    float x;
    float y;
    float z;

    /// Initialize all three components to zero.
    Vec3();
    /// Initialize the X, Y and Z components to the supplied values.
    Vec3(float x, float y, float z);

    /// Compute this vector crossed with the other using the right-hand rule. The result is
    /// perpendicular to both inputs unless they are parallel.
    Vec3 Cross(const Vec3& other) const;
    /// Compute the scalar dot product, used for projections, squared lengths and measuring
    /// alignment. Neither vector is modified.
    float Dot(const Vec3& other) const;
    /// Compute squared Euclidean magnitude without a square root, useful for inexpensive zero/range
    /// checks.
    float LengthSquared() const;
    /// Compute Euclidean magnitude from LengthSquared().
    float Length() const;
    /// Normalize this vector in place. Divide components only for a positive magnitude, leaving the
    /// zero vector unchanged.
    void Normalize();
    /// Return a normalized copy while retaining the original vector. A zero vector remains zero
    /// instead of producing a division by zero.
    Vec3 Normalized() const;

    /// Add corresponding components to produce a new vector without modifying either operand.
    Vec3 operator+(const Vec3& other) const;
    /// Subtract the other vector's corresponding components without modifying either operand.
    Vec3 operator-(const Vec3& other) const;
    /// Scale this vector by a scalar on the right, returning a new vector.
    Vec3 operator*(float scalar) const;
};

/// Support scalar-on-the-left multiplication by scaling every vector component.
Vec3 operator*(float scalar, const Vec3& vector);

// Analytic two-link IK. Unreachable targets are clamped without stretching.
/// Solve a two-link chain analytically using the law of cosines and a projected bend hint. Clamp
/// unreachable targets and return both the joint and reached endpoint so neither segment stretches.
void SolveTwoBoneIK(const Vec3& root, const Vec3& target,
                    const Vec3& bendDirection, float upperLength, float lowerLength,
                    Vec3& joint, Vec3& end);

#endif


