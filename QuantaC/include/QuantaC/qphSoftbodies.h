#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>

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

QPH_EXTERN_C_END
