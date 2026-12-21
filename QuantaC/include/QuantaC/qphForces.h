#pragma once

#include <QuantaC/qphBase.h>
#include <QuantaC/qphMath.h>
#include <QuantaC/qphHandles.h>
#include <QuantaC/qphWorld.h>
#include <QuantaC/qphColliders.h>

QPH_EXTERN_C_BEGIN

// ---- Fluids and explosions ----

/** @brief A fluid moving at a velocity, like wind or a water current. Same layout as Quanta::FluidFlow. Start from qphFluidFlow_Air or qphFluidFlow_Water. */
typedef struct qphFluidFlow
{
	qphVec3 velocity;	///< The fluid's velocity: in world space when applied directly, in the region's frame in a fluid field.
	float density;		///< The fluid's density.
	float drag;			///< The drag coefficient: the push along the flow.
	float lift;			///< The lift coefficient: the push across the flow, from surfaces at an angle to it.
	float maxSpeed;		///< The most speed through the fluid that counts, to keep the force stable.
	float angularDrag;	///< Fluid fields only: the rate per second at which spin dies down when fully under.
} qphFluidFlow;

/** @brief Creates a flow of air at a velocity, in world space. */
QPH_API qphFluidFlow qphFluidFlow_Air(qphVec3 velocity);
/** @brief Creates a flow of water at a velocity, in world space. */
QPH_API qphFluidFlow qphFluidFlow_Water(qphVec3 velocity);

/** @brief Adds the fluid's drag and lift on the body's colliders for the next step. */
QPH_API void qphRigidbody_ApplyFluidForce(qphWorld* world, qphRigidbodyHandle body, const qphFluidFlow* flow, bool wake);
/** @brief Adds the fluid's drag and lift on the body's colliders for the next step. */
QPH_API void qphSoftbody_ApplyFluidForce(qphWorld* world, qphSoftbodyHandle body, const qphFluidFlow* flow, bool wake);
/** @brief Adds the fluid's drag and lift on one collider to its owner for the next step. Statics, triggers, meshes and height fields are skipped. */
QPH_API void qphCollider_ApplyFluidForce(qphWorld* world, qphColliderHandle collider, const qphFluidFlow* flow, bool wake);

/** @brief A blast that pushes everything around it away from its center, once. Same layout as Quanta::Explosion. Start from qphDefaultExplosion(). */
typedef struct qphExplosion
{
	qphVec3 position;		///< The center, in world space.
	float radius;			///< The distance from the center up to which the blast has full strength.
	float falloff;			///< The distance beyond the radius over which the strength fades to zero.
	float impulsePerArea;	///< The impulse per unit of area facing the blast.
	qphLayerMask layerMask;	///< The layers it affects.
} qphExplosion;

/** @brief Gets a blast at the origin: radius 1, no falloff, impulse 1 per unit area, every layer. */
QPH_API qphExplosion qphDefaultExplosion(void);
/** @brief Pushes the bodies in the explosion's reach away, waking them. */
QPH_API void qphWorld_Explode(qphWorld* world, const qphExplosion* explosion);
/** @brief Pushes one collider's body as if the explosion went off, waking it. */
QPH_API void qphCollider_ApplyExplosion(qphWorld* world, qphColliderHandle collider, const qphExplosion* explosion);

// ---- Force fields ----

/** @brief The shape of a force field's region. Same values as Quanta::FieldRegion::Type. */
typedef enum qphFieldRegionType
{
	qphFieldRegionType_Infinite,	///< Everywhere.
	qphFieldRegionType_Sphere,		///< Inside a sphere.
	qphFieldRegionType_Box,			///< Inside a box.
} qphFieldRegionType;

/** @brief Where a force field acts. Converted to and from Quanta::FieldRegion. */
typedef struct qphFieldRegion
{
	int32_t type;		///< A qphFieldRegionType.
	qphPose pose;		///< The center and frame, in world space. Directional effects are in this frame. Infinite regions use the rotation only, spheres the position only.
	float radius;		///< Spheres only: the radius.
	qphVec3 extents;	///< Boxes only: the full size, like a box collider's.
} qphFieldRegion;

/** @brief The kind of a force field's effect. Same values as Quanta::FieldEffect::Type. */
typedef enum qphFieldEffectType
{
	qphFieldEffectType_Force,				///< The same force on every body.
	qphFieldEffectType_Acceleration,		///< The same acceleration on every body.
	qphFieldEffectType_RadialForce,			///< A force away from the region's center.
	qphFieldEffectType_RadialAcceleration,	///< An acceleration away from the region's center.
	qphFieldEffectType_Gravity,				///< Replaces the world's gravity.
	qphFieldEffectType_RadialGravity,		///< Replaces the world's gravity with gravity away from the region's center.
	qphFieldEffectType_Fluid,				///< Drag, lift and buoyancy from a fluid.
} qphFieldEffectType;

/** @brief What a force field does to the bodies inside it. Same layout as Quanta::FieldEffect. */
typedef struct qphFieldEffect
{
	int32_t type;		///< A qphFieldEffectType.
	qphVec3 vector;		///< Directional effects: the force or acceleration, in the region's frame.
	float strength;		///< Radial effects: the force or acceleration away from the region's center. Negative pulls in.
	int32_t priority;	///< Gravity effects only: where gravity fields overlap, the highest priority wins. Equal priorities add up.
	qphFluidFlow flow;	///< Fluid effects only: the fluid. Its velocity is in the region's frame.
	bool buoyancy;		///< Fluid effects only: whether the fluid floats what's lighter than it. A box region's top face is the surface.
} qphFieldEffect;

/** @brief How a force field's strength fades towards its region's edge. Same values as Quanta::FieldFalloff. */
typedef enum qphFieldFalloff
{
	qphFieldFalloff_None,	///< Full strength everywhere inside.
	qphFieldFalloff_Linear,	///< Full at the center, zero at the edge.
} qphFieldFalloff;

/** @brief Describes a force field. Start from qphDefaultForceFieldDescription(). */
typedef struct qphForceFieldDescription
{
	qphFieldRegion region;	///< Where the field acts.
	qphFieldEffect effect;	///< What the field does.
	int32_t falloff;		///< A qphFieldFalloff.
	qphLayerMask layerMask;	///< The layers it affects.
} qphForceFieldDescription;

/** @brief Gets a field with no effect (a zero force), everywhere, without falloff, on every layer. */
QPH_API qphForceFieldDescription qphDefaultForceFieldDescription(void);
/** @brief Gets an effect of the given type with the C++ defaults: zero vector and strength, priority 0, still air, buoyancy on. */
QPH_API qphFieldEffect qphDefaultFieldEffect(qphFieldEffectType type);

/** @brief Adds a force field. */
QPH_API qphForceFieldHandle qphWorld_AddForceField(qphWorld* world, const qphForceFieldDescription* desc);
/** @brief Returns whether the force field exists. */
QPH_API bool qphWorld_ForceFieldExists(const qphWorld* world, qphForceFieldHandle field);
/** @brief Gets the field's current description. */
QPH_API qphForceFieldDescription qphWorld_GetForceFieldDescription(const qphWorld* world, qphForceFieldHandle field);
/** @brief Removes the force field. */
QPH_API void qphWorld_RemoveForceField(qphWorld* world, qphForceFieldHandle field);

// Setters wake the bodies in the field's region.

/** @brief Replaces the field's whole description. */
QPH_API void qphForceField_SetDescription(qphWorld* world, qphForceFieldHandle field, const qphForceFieldDescription* desc);
/** @brief Gets the region's pose in world space. */
QPH_API qphPose qphForceField_GetPose(const qphWorld* world, qphForceFieldHandle field);
/** @brief Moves and turns the region. */
QPH_API void qphForceField_SetPose(qphWorld* world, qphForceFieldHandle field, qphPose pose);
/** @brief Gets the region's center, in world space. */
QPH_API qphVec3 qphForceField_GetPosition(const qphWorld* world, qphForceFieldHandle field);
/** @brief Moves the region, keeping its rotation. */
QPH_API void qphForceField_SetPosition(qphWorld* world, qphForceFieldHandle field, qphVec3 position);
/** @brief Gets the region's rotation, in world space. */
QPH_API qphQuat qphForceField_GetRotation(const qphWorld* world, qphForceFieldHandle field);
/** @brief Rotates the region, keeping its position. */
QPH_API void qphForceField_SetRotation(qphWorld* world, qphForceFieldHandle field, qphQuat rotation);
/** @brief Gets the region. */
QPH_API qphFieldRegion qphForceField_GetRegion(const qphWorld* world, qphForceFieldHandle field);
/** @brief Sets the region. */
QPH_API void qphForceField_SetRegion(qphWorld* world, qphForceFieldHandle field, const qphFieldRegion* region);
/** @brief Gets the effect. */
QPH_API qphFieldEffect qphForceField_GetEffect(const qphWorld* world, qphForceFieldHandle field);
/** @brief Sets the effect. */
QPH_API void qphForceField_SetEffect(qphWorld* world, qphForceFieldHandle field, const qphFieldEffect* effect);
/** @brief Gets how the strength fades towards the region's edge. */
QPH_API qphFieldFalloff qphForceField_GetFalloff(const qphWorld* world, qphForceFieldHandle field);
/** @brief Sets how the strength fades towards the region's edge. */
QPH_API void qphForceField_SetFalloff(qphWorld* world, qphForceFieldHandle field, qphFieldFalloff falloff);
/** @brief Gets the layers the field affects. */
QPH_API qphLayerMask qphForceField_GetLayerMask(const qphWorld* world, qphForceFieldHandle field);
/** @brief Sets the layers the field affects. */
QPH_API void qphForceField_SetLayerMask(qphWorld* world, qphForceFieldHandle field, qphLayerMask layerMask);

QPH_EXTERN_C_END
