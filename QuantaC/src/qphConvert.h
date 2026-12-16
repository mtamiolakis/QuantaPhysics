#pragma once

#include <QuantaC/QuantaC.h>

#include <Quanta.h>

#include <cstddef>

// The C types are the C++ types seen from C, so they're cast, not copied.
static_assert(sizeof(qphVec3) == sizeof(Quanta::Math::Vector3), "qphVec3 must match Vector3");
static_assert(offsetof(qphVec3, z) == offsetof(Quanta::Math::Vector3, z), "qphVec3 must match Vector3");
static_assert(sizeof(qphQuat) == sizeof(Quanta::Math::Quaternion), "qphQuat must match Quaternion");
static_assert(offsetof(qphQuat, w) == offsetof(Quanta::Math::Quaternion, w), "qphQuat must match Quaternion");
static_assert(sizeof(qphPose) == sizeof(Quanta::Math::Pose), "qphPose must match Pose");
static_assert(offsetof(qphPose, rotation) == offsetof(Quanta::Math::Pose, rotation), "qphPose must match Pose");

static_assert(sizeof(qphRigidbodyHandle) == sizeof(Quanta::RigidbodyHandle), "Handles must match");
static_assert(sizeof(qphColliderHandle) == sizeof(Quanta::ColliderHandle), "Handles must match");
static_assert(sizeof(qphSoftbodyHandle) == sizeof(Quanta::SoftbodyHandle), "Handles must match");
static_assert(sizeof(qphShapeHandle) == sizeof(Quanta::ShapeHandle), "Handles must match");

// Checks a field's offset, so a field added or reordered in C++ fails the build here.
#define QPH_CHECK_FIELD(c, cpp, field) static_assert(offsetof(c, field) == offsetof(cpp, field), #c " must match " #cpp ": " #field)

static_assert(sizeof(qphWorldOptions) == sizeof(Quanta::PhysicsWorldOptions), "qphWorldOptions must match PhysicsWorldOptions");
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, gravity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solverSubsteps);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveDistanceConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveTetrahedronVolumeConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveTetrahedronElasticityConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveDihedralBendConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveSegmentBendConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, broadPhaseMargin);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, speculativeDistance);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, softSpeculativeDistance);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, contactReuseDistance);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, contactReuseAngle);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, collisionMatrix);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxLinearVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxAngularVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxParticleVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, restitutionThreshold);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxDepenetrationVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, enableSleeping);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, useGyroscopicTerm);

inline Quanta::PhysicsWorld* ToCpp(qphWorld* world) { return reinterpret_cast<Quanta::PhysicsWorld*>(world); }
inline const Quanta::PhysicsWorld* ToCpp(const qphWorld* world) { return reinterpret_cast<const Quanta::PhysicsWorld*>(world); }
inline qphWorld* ToC(Quanta::PhysicsWorld* world) { return reinterpret_cast<qphWorld*>(world); }

inline Quanta::PhysicsWorldOptions* ToCpp(qphWorldOptions* options) { return reinterpret_cast<Quanta::PhysicsWorldOptions*>(options); }
inline const Quanta::PhysicsWorldOptions& ToCpp(const qphWorldOptions& options) { return reinterpret_cast<const Quanta::PhysicsWorldOptions&>(options); }
inline const qphWorldOptions& ToC(const Quanta::PhysicsWorldOptions& options) { return reinterpret_cast<const qphWorldOptions&>(options); }
