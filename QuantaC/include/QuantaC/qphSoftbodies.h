#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphSpans.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphShapes.h>
#include <QuantaC/qphColliders.h>

QPH_EXTERN_C_BEGIN

// ---- Description ----

/** @brief A softbody description: particles held together by constraints. Fill it with a builder, then add it with qphWorld_AddSoftbody. */
typedef struct qphSoftbodyDescription qphSoftbodyDescription;

/** @brief One particle of a softbody description. Same layout as Quanta::ParticleDescription. */
typedef struct qphParticleDescription
{
	qphVec3 position;	///< The position, relative to the body's spawn pose.
	float mass;			///< The mass. Must be positive, even for a pinned particle: it's used when the particle is unpinned.
	bool pinned;		///< Whether the particle stays where it spawns, ignoring forces and constraints.
} qphParticleDescription;

/** @brief An editable list of a description's particles. Valid until the description's particles are rebuilt, cleared or it's destroyed. */
typedef struct qphParticleDescriptionSpan
{
	qphParticleDescription* data;	///< The first particle.
	int32_t count;					///< The number of particles.
} qphParticleDescriptionSpan;

/** @brief A distance constraint of a softbody description: it keeps two particles at a rest distance. Same layout as Quanta::DistanceConstraintDescription. */
typedef struct qphDistanceConstraintDescription
{
	int32_t particleAIndex;	///< The first particle.
	int32_t particleBIndex;	///< The second particle.
	float restDistance;	///< The distance to keep. Can't be negative.
	int32_t physicsMaterialIndex;	///< The material, an index into the description's materials.
} qphDistanceConstraintDescription;

/** @brief An editable list of a description's distance constraints. Valid until they're set, rebuilt or cleared, or the description is destroyed. */
typedef struct qphDistanceConstraintDescriptionSpan
{
	qphDistanceConstraintDescription* data;	///< The first constraint.
	int32_t count;	///< The number of constraints.
} qphDistanceConstraintDescriptionSpan;

/** @brief A tetrahedron volume constraint of a softbody description: it keeps a tetrahedron of four particles at its rest volume. Same layout as Quanta::TetrahedronVolumeConstraintDescription. */
typedef struct qphTetrahedronVolumeConstraintDescription
{
	int32_t particleAIndex;	///< The first corner.
	int32_t particleBIndex;	///< The second corner.
	int32_t particleCIndex;	///< The third corner.
	int32_t particleDIndex;	///< The fourth corner.
	float restVolume;	///< The volume to keep.
	int32_t physicsMaterialIndex;	///< The material, an index into the description's materials.
} qphTetrahedronVolumeConstraintDescription;

/** @brief An editable list of a description's tetrahedron volume constraints. Valid until they're set, rebuilt or cleared, or the description is destroyed. */
typedef struct qphTetrahedronVolumeConstraintDescriptionSpan
{
	qphTetrahedronVolumeConstraintDescription* data;	///< The first constraint.
	int32_t count;	///< The number of constraints.
} qphTetrahedronVolumeConstraintDescriptionSpan;

/** @brief A dihedral bend constraint of a softbody description: it keeps two triangles, (A, B, C) and (A, B, D), at a rest angle. Same layout as Quanta::DihedralBendConstraintDescription. */
typedef struct qphDihedralBendConstraintDescription
{
	int32_t particleAIndex;	///< The first particle on the shared edge.
	int32_t particleBIndex;	///< The second particle on the shared edge.
	int32_t particleCIndex;	///< The first triangle's opposite corner.
	int32_t particleDIndex;	///< The second triangle's opposite corner.
	float restAngle;	///< The signed angle between the triangles at rest, in radians, in [-pi, pi]. 0 is flat.
	int32_t physicsMaterialIndex;	///< The material, an index into the description's materials.
} qphDihedralBendConstraintDescription;

/** @brief An editable list of a description's dihedral bend constraints. Valid until they're set, rebuilt or cleared, or the description is destroyed. */
typedef struct qphDihedralBendConstraintDescriptionSpan
{
	qphDihedralBendConstraintDescription* data;	///< The first constraint.
	int32_t count;	///< The number of constraints.
} qphDihedralBendConstraintDescriptionSpan;

/** @brief A segment bend constraint of a softbody description: it keeps two segments, A-B and B-C, at a rest bend. Same layout as Quanta::SegmentBendConstraintDescription. */
typedef struct qphSegmentBendConstraintDescription
{
	int32_t particleAIndex;	///< The first end particle.
	int32_t particleBIndex;	///< The middle particle, shared by the two segments.
	int32_t particleCIndex;	///< The second end particle.
	float restHeight;	///< The middle particle's distance from the three particles' center at rest. Can't be negative. 0 is straight.
	int32_t physicsMaterialIndex;	///< The material, an index into the description's materials.
} qphSegmentBendConstraintDescription;

/** @brief An editable list of a description's segment bend constraints. Valid until they're set, rebuilt or cleared, or the description is destroyed. */
typedef struct qphSegmentBendConstraintDescriptionSpan
{
	qphSegmentBendConstraintDescription* data;	///< The first constraint.
	int32_t count;	///< The number of constraints.
} qphSegmentBendConstraintDescriptionSpan;

/** @brief A tetrahedron elasticity constraint of a softbody description: it makes a tetrahedron resist stretching, shearing and compression from its rest shape. Same layout as Quanta::TetrahedronElasticityConstraintDescription. */
typedef struct qphTetrahedronElasticityConstraintDescription
{
	int32_t particleAIndex;	///< The first corner.
	int32_t particleBIndex;	///< The second corner.
	int32_t particleCIndex;	///< The third corner.
	int32_t particleDIndex;	///< The fourth corner.
	qphVec3 invRestEdges[3];	///< The inverse of the rest edge matrix [b - a, c - a, d - a], as columns.
	float restVolume;	///< The volume at rest. Must be positive.
	int32_t physicsMaterialIndex;	///< The material, an index into the description's materials.
} qphTetrahedronElasticityConstraintDescription;

/** @brief An editable list of a description's tetrahedron elasticity constraints. Valid until they're set, rebuilt or cleared, or the description is destroyed. */
typedef struct qphTetrahedronElasticityConstraintDescriptionSpan
{
	qphTetrahedronElasticityConstraintDescription* data;	///< The first constraint.
	int32_t count;	///< The number of constraints.
} qphTetrahedronElasticityConstraintDescriptionSpan;

/** @brief How stiff a softbody's constraints are. Same layout as Quanta::SoftPhysicsMaterialDescription. A compliance is the inverse of stiffness: 0 is rigid. */
typedef struct qphSoftPhysicsMaterialDescription
{
	float tetrahedronVolumeConstraintCompliance;	///< The volume constraints' compliance. Can't be negative.
	float distanceConstraintCompliance;				///< The distance constraints' compliance. Can't be negative.
	float dihedralBendConstraintCompliance;			///< The dihedral bend constraints' compliance. Can't be negative.
	float segmentBendConstraintCompliance;			///< The segment bend constraints' compliance. Can't be negative.
	float tetrahedronElasticityYoungModulus;		///< The elasticity constraints' resistance to stretching and shearing, in pascals. Must be positive.
	float tetrahedronElasticityPoissonRatio;		///< How well the elasticity constraints keep their volume, in (0, 0.5).
	float tetrahedronElasticityHydrostaticDamping;	///< The elasticity constraints' resistance to fast volume change, in seconds. 0 for none.
	float tetrahedronElasticityDeviatoricDamping;	///< The elasticity constraints' resistance to fast shape change, in seconds. 0 for none.
} qphSoftPhysicsMaterialDescription;

/** @brief An editable list of a description's materials. Valid until a material is added or the description is destroyed. */
typedef struct qphSoftPhysicsMaterialDescriptionSpan
{
	qphSoftPhysicsMaterialDescription* data;	///< The first material.
	int32_t count;								///< The number of materials.
} qphSoftPhysicsMaterialDescriptionSpan;

/** @brief Gets a material with medium stiffness, the one a new description starts with. */
QPH_API qphSoftPhysicsMaterialDescription qphDefaultSoftPhysicsMaterialDescription(void);

/** @brief Creates an empty description with the default material. Destroy it with qphDestroySoftbodyDescription. */
QPH_API qphSoftbodyDescription* qphCreateSoftbodyDescription(void);

/** @brief Destroys a description. Bodies added from it are unaffected. */
QPH_API void qphDestroySoftbodyDescription(qphSoftbodyDescription* desc);

/** @brief Removes the particles, constraints and groups, keeping the materials and settings. */
QPH_API void qphSoftbodyDescription_ClearGeometry(qphSoftbodyDescription* desc);

/** @brief Gets the particles, to read or edit them in place. */
QPH_API qphParticleDescriptionSpan qphSoftbodyDescription_GetParticles(qphSoftbodyDescription* desc);

/** @brief Replaces the particles with a copy of the array. The constraints and groups keep their particle indices. */
QPH_API void qphSoftbodyDescription_SetParticles(qphSoftbodyDescription* desc, const qphParticleDescription* particles, int32_t count);

/** @brief Gets the distance constraints, to read or edit them in place. */
QPH_API qphDistanceConstraintDescriptionSpan qphSoftbodyDescription_GetDistanceConstraints(qphSoftbodyDescription* desc);
/** @brief Replaces the distance constraints with a copy of the array. */
QPH_API void qphSoftbodyDescription_SetDistanceConstraints(qphSoftbodyDescription* desc, const qphDistanceConstraintDescription* constraints, int32_t count);

/** @brief Gets the tetrahedron volume constraints, to read or edit them in place. */
QPH_API qphTetrahedronVolumeConstraintDescriptionSpan qphSoftbodyDescription_GetTetrahedronVolumeConstraints(qphSoftbodyDescription* desc);
/** @brief Replaces the tetrahedron volume constraints with a copy of the array. */
QPH_API void qphSoftbodyDescription_SetTetrahedronVolumeConstraints(qphSoftbodyDescription* desc, const qphTetrahedronVolumeConstraintDescription* constraints, int32_t count);

/** @brief Gets the dihedral bend constraints, to read or edit them in place. */
QPH_API qphDihedralBendConstraintDescriptionSpan qphSoftbodyDescription_GetDihedralBendConstraints(qphSoftbodyDescription* desc);
/** @brief Replaces the dihedral bend constraints with a copy of the array. */
QPH_API void qphSoftbodyDescription_SetDihedralBendConstraints(qphSoftbodyDescription* desc, const qphDihedralBendConstraintDescription* constraints, int32_t count);

/** @brief Gets the segment bend constraints, to read or edit them in place. */
QPH_API qphSegmentBendConstraintDescriptionSpan qphSoftbodyDescription_GetSegmentBendConstraints(qphSoftbodyDescription* desc);
/** @brief Replaces the segment bend constraints with a copy of the array. */
QPH_API void qphSoftbodyDescription_SetSegmentBendConstraints(qphSoftbodyDescription* desc, const qphSegmentBendConstraintDescription* constraints, int32_t count);

/** @brief Gets the tetrahedron elasticity constraints, to read or edit them in place. */
QPH_API qphTetrahedronElasticityConstraintDescriptionSpan qphSoftbodyDescription_GetTetrahedronElasticityConstraints(qphSoftbodyDescription* desc);
/** @brief Replaces the tetrahedron elasticity constraints with a copy of the array. */
QPH_API void qphSoftbodyDescription_SetTetrahedronElasticityConstraints(qphSoftbodyDescription* desc, const qphTetrahedronElasticityConstraintDescription* constraints, int32_t count);

/** @brief Gets the number of particle groups. The volumetric builder makes one per submesh. */
QPH_API int32_t qphSoftbodyDescription_GetParticleGroupCount(const qphSoftbodyDescription* desc);
/** @brief Gets a group's particles. Valid until a group is added, or the groups are rebuilt or cleared. */
QPH_API qphUInt32Span qphSoftbodyDescription_GetParticleGroup(const qphSoftbodyDescription* desc, int32_t groupIndex);
/** @brief Adds a group with a copy of the particle indices and returns its index. */
QPH_API int32_t qphSoftbodyDescription_AddParticleGroup(qphSoftbodyDescription* desc, const uint32_t* particles, int32_t count);
/** @brief Removes all the particle groups. */
QPH_API void qphSoftbodyDescription_ClearParticleGroups(qphSoftbodyDescription* desc);

/** @brief Pins particles, so they stay where they spawn. */
QPH_API void qphSoftbodyDescription_PinParticles(qphSoftbodyDescription* desc, const uint32_t* indices, int32_t count);

/** @brief Gets the materials the constraints pick from, to read or edit them in place. */
QPH_API qphSoftPhysicsMaterialDescriptionSpan qphSoftbodyDescription_GetMaterials(qphSoftbodyDescription* desc);

/** @brief Adds a material and returns its index, for the builders' per-element materials. */
QPH_API int32_t qphSoftbodyDescription_AddMaterial(qphSoftbodyDescription* desc, const qphSoftPhysicsMaterialDescription* material);

/** @brief Gets how much the particles' velocity is damped. */
QPH_API float qphSoftbodyDescription_GetParticleDamping(const qphSoftbodyDescription* desc);
/** @brief Sets how much the particles' velocity is damped. Can't be negative. */
QPH_API void qphSoftbodyDescription_SetParticleDamping(qphSoftbodyDescription* desc, float damping);

/** @brief Gets the multiplier on the world's gravity. */
QPH_API float qphSoftbodyDescription_GetGravityScale(const qphSoftbodyDescription* desc);
/** @brief Sets the multiplier on the world's gravity. 0 turns gravity off. */
QPH_API void qphSoftbodyDescription_SetGravityScale(qphSoftbodyDescription* desc, float scale);

/** @brief Gets the particles' average speed below which the body may fall asleep. */
QPH_API float qphSoftbodyDescription_GetSleepVelocityThreshold(const qphSoftbodyDescription* desc);
/** @brief Sets the particles' average speed below which the body may fall asleep. Can't be negative. */
QPH_API void qphSoftbodyDescription_SetSleepVelocityThreshold(qphSoftbodyDescription* desc, float threshold);

/** @brief Gets how long the body must stay below the sleep speed to fall asleep, in seconds. */
QPH_API float qphSoftbodyDescription_GetSleepTime(const qphSoftbodyDescription* desc);
/** @brief Sets how long the body must stay below the sleep speed to fall asleep, in seconds. Can't be negative. */
QPH_API void qphSoftbodyDescription_SetSleepTime(qphSoftbodyDescription* desc, float time);

// ---- Particle selection ----
// Each finds particles of a description, for pinning or attaching them. Positions are relative to the body's spawn pose.
// Each returns how many particles match and writes as many as fit in outParticles.

/** @brief Finds the particles inside a box. */
QPH_API int32_t qphParticleSelection_InBox(const qphSoftbodyDescription* desc, qphPose pose, qphVec3 halfExtents, uint32_t* outParticles, int32_t capacity);

/** @brief Finds the particles inside a sphere. */
QPH_API int32_t qphParticleSelection_InSphere(const qphSoftbodyDescription* desc, qphVec3 center, float radius, uint32_t* outParticles, int32_t capacity);

/** @brief Finds the particles furthest along a direction, within tolerance of the furthest one, like the top edge of a cloth. The direction can't be zero. */
QPH_API int32_t qphParticleSelection_Furthest(const qphSoftbodyDescription* desc, qphVec3 direction, float tolerance, uint32_t* outParticles, int32_t capacity);

/** @brief Finds the particles of a group. The volumetric builder makes one group per submesh. */
QPH_API int32_t qphParticleSelection_InGroup(const qphSoftbodyDescription* desc, int32_t groupIndex, uint32_t* outParticles, int32_t capacity);

// ---- World ----

/** @brief Adds a softbody at the pose. The description can be destroyed right after. */
QPH_API qphSoftbodyHandle qphWorld_AddSoftbody(qphWorld* world, const qphSoftbodyDescription* desc, qphPose spawnPose);

/** @brief Removes the softbody, with its colliders and joints. Its shapes aren't removed. */
QPH_API void qphWorld_RemoveSoftbody(qphWorld* world, qphSoftbodyHandle body);

/** @brief Returns whether the softbody exists. */
QPH_API bool qphWorld_SoftbodyExists(const qphWorld* world, qphSoftbodyHandle body);

/** @brief Gets the number of softbodies. */
QPH_API int32_t qphWorld_GetSoftbodyCount(const qphWorld* world);

/** @brief A read-only list of softbody handles owned by the world. Same layout as Quanta::Collections::Span<SoftbodyHandle>. */
typedef struct qphSoftbodyHandleSpan
{
	const qphSoftbodyHandle* data;	///< The first handle.
	int32_t count;					///< The number of handles.
} qphSoftbodyHandleSpan;

/** @brief Gets the awake softbodies. Valid until the next step, or until a softbody is added, removed, put to sleep or woken. */
QPH_API qphSoftbodyHandleSpan qphWorld_GetActiveSoftbodies(const qphWorld* world);

// ---- Softbody ----

/** @brief Gets how much the particles' velocity is damped. */
QPH_API float qphSoftbody_GetDamping(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Sets how much the particles' velocity is damped. Can't be negative. */
QPH_API void qphSoftbody_SetDamping(qphWorld* world, qphSoftbodyHandle body, float damping);

/** @brief Gets the multiplier on the world's gravity. */
QPH_API float qphSoftbody_GetGravityScale(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Sets the multiplier on the world's gravity. 0 turns gravity off. */
QPH_API void qphSoftbody_SetGravityScale(qphWorld* world, qphSoftbodyHandle body, float scale);

/** @brief Stops every particle. */
QPH_API void qphSoftbody_StopMotion(qphWorld* world, qphSoftbodyHandle body);

/** @brief Moves every pinned particle by a rigid transform, in world space, over the next step. To follow a pose, pass newPose * inverse(oldPose). */
QPH_API void qphSoftbody_MovePinnedParticles(qphWorld* world, qphSoftbodyHandle body, qphPose transform, float dt);

/** @brief Moves the listed pinned particles by a rigid transform, in world space, over the next step. The particles must be pinned. */
QPH_API void qphSoftbody_MovePinnedParticleList(qphWorld* world, qphSoftbodyHandle body, const uint32_t* particles, int32_t count, qphPose transform, float dt);

/** @brief Gets the number of particles. */
QPH_API int32_t qphSoftbody_GetParticleCount(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Gets the number of distance constraints. */
QPH_API int32_t qphSoftbody_GetDistanceConstraintCount(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Gets the number of tetrahedron volume constraints. */
QPH_API int32_t qphSoftbody_GetTetrahedronVolumeConstraintCount(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Gets the number of dihedral bend constraints. */
QPH_API int32_t qphSoftbody_GetDihedralBendConstraintCount(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Gets the number of segment bend constraints. */
QPH_API int32_t qphSoftbody_GetSegmentBendConstraintCount(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Gets the number of tetrahedron elasticity constraints. */
QPH_API int32_t qphSoftbody_GetTetrahedronElasticityConstraintCount(const qphWorld* world, qphSoftbodyHandle body);

/** @brief Returns whether the body has been still for its sleep time. It falls asleep once every body in its island is a candidate. */
QPH_API bool qphSoftbody_IsSleepCandidate(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Returns whether the body is asleep. */
QPH_API bool qphSoftbody_IsSleeping(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Wakes the body, and the bodies it touches or is joined to, at the start of the next step. */
QPH_API void qphSoftbody_WakeUp(qphWorld* world, qphSoftbodyHandle body);

/** @brief Gets the particles' average speed below which the body may fall asleep. */
QPH_API float qphSoftbody_GetSleepVelocityThreshold(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Sets the particles' average speed below which the body may fall asleep. Can't be negative. */
QPH_API void qphSoftbody_SetSleepVelocityThreshold(qphWorld* world, qphSoftbodyHandle body, float threshold);

/** @brief Gets how long the body must stay below its sleep speed to become a sleep candidate, in seconds. */
QPH_API float qphSoftbody_GetSleepTime(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Sets how long the body must stay below its sleep speed to become a sleep candidate, in seconds. Can't be negative. */
QPH_API void qphSoftbody_SetSleepTime(qphWorld* world, qphSoftbodyHandle body, float time);

/** @brief Gets the number of materials. */
QPH_API int32_t qphSoftbody_GetMaterialCount(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Gets a material. */
QPH_API qphSoftPhysicsMaterialDescription qphSoftbody_GetMaterial(const qphWorld* world, qphSoftbodyHandle body, int32_t index);
/** @brief Replaces a material. The constraints using it change stiffness from the next step. */
QPH_API void qphSoftbody_SetMaterial(qphWorld* world, qphSoftbodyHandle body, int32_t index, const qphSoftPhysicsMaterialDescription* material);

/** @brief Applies a force to the whole body during the next step, spread over its particles by mass. Pinned particles ignore it. */
QPH_API void qphSoftbody_ApplyForce(qphWorld* world, qphSoftbodyHandle body, qphVec3 force, bool wake);
/** @brief Gets the force applied to the whole body so far for the next step. */
QPH_API qphVec3 qphSoftbody_GetAppliedForce(const qphWorld* world, qphSoftbodyHandle body);
/** @brief Applies an impulse to the whole body, spread over its particles by mass, changing their velocity at once. */
QPH_API void qphSoftbody_ApplyImpulse(qphWorld* world, qphSoftbodyHandle body, qphVec3 impulse, bool wake);

/** @brief Finds the particles inside a sphere at the pose, in world space. particleRadius 0 tests their centers. Stops once outParticles is full and returns how many it wrote. */
QPH_API int32_t qphSoftbody_QuerySphereParticles(const qphWorld* world, qphSoftbodyHandle body, const qphSphereDescription* shape, qphPose pose, float particleRadius, uint32_t* outParticles, int32_t capacity);
/** @brief Finds the particles inside a box at the pose, in world space. particleRadius 0 tests their centers. Stops once outParticles is full and returns how many it wrote. */
QPH_API int32_t qphSoftbody_QueryBoxParticles(const qphWorld* world, qphSoftbodyHandle body, const qphBoxDescription* shape, qphPose pose, float particleRadius, uint32_t* outParticles, int32_t capacity);
/** @brief Finds the particles inside a capsule at the pose, in world space. particleRadius 0 tests their centers. Stops once outParticles is full and returns how many it wrote. */
QPH_API int32_t qphSoftbody_QueryCapsuleParticles(const qphWorld* world, qphSoftbodyHandle body, const qphCapsuleDescription* shape, qphPose pose, float particleRadius, uint32_t* outParticles, int32_t capacity);

/** @brief Gets the colliders attached to the body. Valid until one is added to or removed from it. */
QPH_API qphColliderHandleSpan qphSoftbody_GetAttachedColliders(const qphWorld* world, qphSoftbodyHandle body);

/**
 * @brief Gets the particles' positions, in world space, in the description's order. Read element i at `(const char*)data + i * stride`.
 * @return The positions, valid until the next step, or until the body is removed, put to sleep or woken. Empty for an invalid handle.
 */
QPH_API qphVec3StridedSpan qphSoftbody_GetParticlePositions(const qphWorld* world, qphSoftbodyHandle body);

/** @brief Computes the bounds of the body's particles, in world space. */
QPH_API qphBounds qphSoftbody_ComputeBounds(const qphWorld* world, qphSoftbodyHandle body);

// ---- Particle ----
// A particle is a body and its index, from 0 to the particle count.

/** @brief Returns whether the particle is pinned. */
QPH_API bool qphParticle_IsPinned(const qphWorld* world, qphSoftbodyHandle body, int32_t particle);
/** @brief Pins or unpins the particle. A pinned particle ignores forces and constraints, and moves only with qphParticle_MovePinned. */
QPH_API void qphParticle_SetPinned(qphWorld* world, qphSoftbodyHandle body, int32_t particle, bool pinned);
/** @brief Moves a pinned particle to the target, in world space, over the next step. The velocity is kept, so call it every step while following a path. */
QPH_API void qphParticle_MovePinned(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 target, float dt);

/** @brief Gets the particle's mass. Pinned particles keep theirs for when they're unpinned. */
QPH_API float qphParticle_GetMass(const qphWorld* world, qphSoftbodyHandle body, int32_t particle);
/** @brief Sets the particle's mass. Must be positive. */
QPH_API void qphParticle_SetMass(qphWorld* world, qphSoftbodyHandle body, int32_t particle, float mass);

/** @brief Gets the particle's position, in world space. */
QPH_API qphVec3 qphParticle_GetPosition(const qphWorld* world, qphSoftbodyHandle body, int32_t particle);
/** @brief Moves the particle to the position, in world space, without giving it velocity. */
QPH_API void qphParticle_SetPosition(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 position);

/** @brief Gets the particle's velocity, in world space. */
QPH_API qphVec3 qphParticle_GetVelocity(const qphWorld* world, qphSoftbodyHandle body, int32_t particle);
/** @brief Sets the particle's velocity, in world space. */
QPH_API void qphParticle_SetVelocity(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 velocity);

/** @brief Applies a force to the particle during the next step. Ignored on pinned particles. */
QPH_API void qphParticle_ApplyForce(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 force, bool wake);
/** @brief Applies an impulse to the particle, changing its velocity at once. Ignored on pinned particles. */
QPH_API void qphParticle_ApplyImpulse(qphWorld* world, qphSoftbodyHandle body, int32_t particle, qphVec3 impulse, bool wake);

QPH_EXTERN_C_END
