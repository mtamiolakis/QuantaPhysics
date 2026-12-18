#pragma once

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Diagnostics/Log.h>

#include <QUANTA_API.h>

#include <Quanta/PhysicsWorldConfiguration.h>
#include <Quanta/PhysicsWorldOptions.h>

#include <Quanta/Solver/XPBDSolver.h>

#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/SoftbodyRef.h>

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>

#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>
#include <Quanta/Joints/Descriptions/FixedJointDescription.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>
#include <Quanta/Joints/Descriptions/HingeJointDescription.h>
#include <Quanta/Joints/Descriptions/SliderJointDescription.h>

#include <Quanta/Shapes/ShapeCollection.h>
#include <Quanta/Handles/ShapeHandle.h>

#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/ColliderDescription.h>
#include <Quanta/Collisions/ColliderRef.h>

#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>
#include <Quanta/SurfaceMaterials/SurfaceMaterialCollection.h>

#include <Quanta/Forces/ForceFieldCollection.h>
#include <Quanta/Forces/ForceFieldRef.h>

#include <Quanta/Collisions/BroadPhase/BroadPhase.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Collisions/NarrowPhase/NarrowPhase.h>
#include <Quanta/Collisions/NarrowPhase/Contact.h>
#include <Quanta/Collisions/CollisionFilter.h>

#include <Quanta/Math/Geometry.h>
#include <Quanta/Collisions/LayerMask.h>

#include <Quanta/Queries/RaycastResult.h>
#include <Quanta/Queries/RayTests.h>
#include <Quanta/Queries/ShapecastResult.h>
#include <Quanta/Queries/ShapecastTests.h>

#include <Quanta/Shapes/RayShapeHit.h>
#include <Quanta/Softbodies/RaySoftbodyHit.h>

#include <Quanta/Collisions/Overlap/Overlap.h>

#include <Quanta/Joints/Refs/JointRefBase.h>

#include <Quanta/Collections/ThreadPool.h>

#include <Quanta/Collisions/TriggerSystem.h>
#include <Quanta/Collisions/Contacts/ContactPairCacheStats.h>
#include <Quanta/Collisions/Contacts/ContactPoint.h>

#include <Quanta/ActivityManager/ActivityManager.h>
#include <Quanta/Forces/Explosion.h>

#include <type_traits>

namespace Quanta
{
	class DebugRenderer;
	struct DebugDrawSettings;
	class DistanceJointRef;
	class FixedJointRef;
	class BallJointRef;
	class HingeJointRef;
	class SliderJointRef;
	class BoxShapeRef;
	class SphereShapeRef;
	class CapsuleShapeRef;
	class ConvexHullShapeRef;
	class TriangleMeshShapeRef;
	class HeightFieldShapeRef;
	class SoftbodyParticlesShapeRef;
	class SoftbodySegmentsShapeRef;
	class SoftbodyTrianglesShapeRef;

	/**
	 * @brief The physics simulation world. Holds all the bodies, shapes, colliders, joints and force fields, and steps the simulation forward.
	 * @ingroup World
	 */
	class QUANTA_API PhysicsWorld
	{
		// Engine internals that work on the world's data. Users go through the refs and the public functions.
		friend class TriggerSystem;
		friend class ColliderRef;
		friend class RigidbodyRef;
		friend class SoftbodyRef;
		friend class ParticleRef;
		friend class DistanceConstraintRef;
		friend class TetrahedronVolumeConstraintRef;
		friend class DihedralBendConstraintRef;
		friend class SegmentBendConstraintRef;
		friend class TetrahedronElasticityConstraintRef;
		friend class JointRefBase;
		friend class BallJointRef;
		friend class DistanceJointRef;
		friend class FixedJointRef;
		friend class HingeJointRef;
		friend class SliderJointRef;
		friend class ShapeRefBase;
		friend class SoftShapeRefBase;
		friend class BoxShapeRef;
		friend class CapsuleShapeRef;
		friend class ConvexHullShapeRef;
		friend class HeightFieldShapeRef;
		friend class SphereShapeRef;
		friend class TriangleMeshShapeRef;
		friend class SoftbodyParticlesShapeRef;
		friend class SoftbodySegmentsShapeRef;
		friend class SoftbodyTrianglesShapeRef;
		friend class ForceFieldRef;
		friend class ForceFieldEvaluator;
		friend struct QueryHelpers;
		friend int GetColliderElementSoftbodyParticles(const PhysicsWorld& world, ColliderHandle collider, ShapeFeature feature, int index, int outParticles[3]);
		friend bool GetColliderElementTriangle(const PhysicsWorld& world, ColliderHandle collider, ShapeFeature feature, int index,
			Math::Vector3& outA, Math::Vector3& outB, Math::Vector3& outC);
		friend void ApplyExplosion(PhysicsWorld& world, ColliderHandle collider, const Explosion& explosion);
		friend void ApplyFluidForce(PhysicsWorld& world, ColliderHandle collider, const FluidFlow& flow, bool wake);

	public:
		/**
		 * @brief Creates a world with the default configuration and options.
		 *
		 * Same as `PhysicsWorld(PhysicsWorldConfiguration::Default(), PhysicsWorldOptions::Default())`.
		 *
		 * @see PhysicsWorldConfiguration::Default
		 * @see PhysicsWorldOptions::Default
		 */
		PhysicsWorld();

		/**
		 * @brief Creates a world with the given configuration and options.
		 * @param config The configuration (initialization) options for the world.
		 * @param options The world (simulation) options.
		 */
		PhysicsWorld(const PhysicsWorldConfiguration& config, const PhysicsWorldOptions& options);

		/**
		 * @brief Advances the simulation by `dt` seconds.
		 *
		 * The step is split into `PhysicsWorldOptions::solverSubsteps` substeps.
		 * Use a fixed `dt` (for example 1/60 s) for stable, repeatable results.
		 *
		 * @param dt The time to advance, in seconds.
		 *
		 * @note The contact, trigger and joint events of the previous step are cleared at its start:
		 *       read them between steps.
		 * @warning Don't read or change the world from another thread while this runs. Doing so will lead to undefined behaviour.
		 * @see GetContactEvents, GetTriggerEvents, GetJointEvents
		 */
		void TimeStep(float dt);

		/**
		 * @brief Removes everything from the world: bodies, colliders, shapes, joints, force fields and surface materials.
		 *
		 * The configuration and options are kept, and the default surface material is added back.
		 * Every handle and ref from before is invalid afterwards.
		 */
		void Clear();

#pragma region World Options & Config
		/** @name Options and configuration */
		///@{
		/**
		 * @brief Gets the world options.
		 * @return The current options.
		 * @see SetWorldOptions
		 */
		const PhysicsWorldOptions& GetWorldOptions() const;

		/**
		 * @brief Replaces the world options. They take effect from the next step.
		 *
		 * Wakes every body if the gravity, the collision matrix or a softbody constraint toggle changes,
		 * or if sleeping is turned off. A new collision matrix also finds the collider pairs again.
		 *
		 * To change one option, copy the current ones and edit the copy:
		 * @code
		 * PhysicsWorldOptions options = world.GetWorldOptions();
		 * options.gravity = Math::Vector3(0.0f, -1.62f, 0.0f);
		 * world.SetWorldOptions(options);
		 * @endcode
		 *
		 * @param worldOptions The new options. Invalid values assert.
		 * @see GetWorldOptions
		 */
		void SetWorldOptions(const PhysicsWorldOptions& worldOptions);

		/**
		 * @brief Gets the initial configuration of the world.
		 *
		 * The configuration is fixed for the world's lifetime.
		 */
		const PhysicsWorldConfiguration& GetConfiguration() const;

		///@}
#pragma endregion

#pragma region Softbodies
		/** @name Softbodies */
		///@{
		/**
		 * @brief Adds a softbody built from the description.
		 * @param desc The body's description. Particle positions are relative to the body.
		 * @param spawnPose Where the body is placed in the world.
		 * @return The handle of the new softbody.
		 */
		SoftbodyHandle AddSoftbody(const SoftbodyDescription& desc, const Math::Pose& spawnPose);

		/**
		 * @brief Removes the softbody, with its joints and colliders. 
		 * 
		 * Does not remove the shapes of it.
		 * 
		 * @param handle The softbody to remove.
		 * @pre The softbody exists.
		 */
		void RemoveSoftbody(const SoftbodyHandle handle);

		/**
		 * @brief Returns whether a softbody with this handle exists in the world.
		 * @param handle The softbody's handle.
		 */
		bool SoftbodyExists(const SoftbodyHandle handle) const;

		/**
		 * @brief Gets a ref for reading and modifying the softbody.
		 * @param handle The softbody's handle. The returned ref is invalid if the softbody doesn't exist.
		 */
		SoftbodyRef GetSoftbodyRef(const SoftbodyHandle handle);

		/**
		* @brief Gets the number of softbodies in the world.
		*/
		int GetSoftbodyCount() const;

		/**
		 * @brief Gets the awake softbodies.
		 * @return The handles are valid until the next step or until a softbody is added, removed, put to sleep or woken.
		 */
		Collections::Span<SoftbodyHandle> GetActiveSoftbodies() const;

		/**
		 * @brief Calls `f` for every softbody, awake and asleep.
		 * @tparam F A callable taking a SoftbodyHandle as argument.
		 * @param f The function to call. It must not add or remove softbodies.
		 */
		template <typename F>
		void ForEachSoftbody(F&& f) const
		{
			softbodies.ForEach(f);
		}
		///@}
#pragma endregion

#pragma region Rigidbodies
		/** @name Rigidbodies */
		///@{
		/**
		 * @brief Adds a rigidbody built from the description.
		 * @param desc The body's description.
		 * @param spawnPose Where the body is placed in the world.
		 * @return The handle of the new rigidbody.
		 */
		RigidbodyHandle AddRigidbody(const RigidbodyDescription& desc, const Math::Pose& spawnPose);

		/**
		 * @brief Removes the rigidbody, with its joints and colliders. Its shapes are kept.
		 * @param handle The rigidbody to remove.
		 * @pre The rigidbody exists.
		 */
		void RemoveRigidbody(const RigidbodyHandle handle);

		/**
		 * @brief Returns whether a rigidbody with this handle exists in the world.
		 * @param handle The rigidbody's handle.
		 */
		bool RigidbodyExists(const RigidbodyHandle handle) const;

		/**
		 * @brief Gets a ref for reading and modifying the rigidbody.
		 * @param handle The rigidbody's handle. The returned ref is invalid if the rigidbody doesn't exist.
		 */
		RigidbodyRef GetRigidbodyRef(const RigidbodyHandle handle);

		/**
		 * @brief Gets the number of rigidbodies in the world.
		 */
		int GetRigidbodyCount() const;

		/**
		 * @brief Gets the awake rigidbodies.
		 * @return The handles are valid until the next step or until a rigidbody is added, removed, put to sleep or woken.
		 */
		Collections::Span<RigidbodyHandle> GetActiveRigidbodies() const;

		/**
		 * @brief Calls `f` for every rigidbody, awake and asleep.
		 * @tparam F A callable taking a RigidbodyHandle as argument.
		 * @param f The function to call. It must not add or remove rigidbodies.
		 */
		template <typename F>
		void ForEachRigidbody(F&& f) const
		{
			rigidbodies.ForEach(f);
		}
		///@}
#pragma endregion

#pragma region Joints
		/** @name Joints */
		///@{
		/**
		 * @brief Adds a distance joint based on the given joint description. Wakes the joined bodies.
		 * 
		 * A distance joint keeps two bodies at a certain distance.
		 * 
		 * @param desc The joint's description.
		 * @return The handle of the new joint.
		 */
		JointHandle AddDistanceJoint(const DistanceJointDescription& desc);

		/**
		 * @brief Adds a fixed jointbased on the given joint description. Wakes the joined bodies.
		 * 
		 * A fixed joint locks two bodies together.
		 * 
		 * @param desc The joint's description.
		 * @return The handle of the new joint.
		 */
		JointHandle AddFixedJoint(const FixedJointDescription& desc);

		/**
		 * @brief Adds a ball joint based on the given joint description. Wakes the joined bodies.
		 * 
		 * A ball joint lets two bodies rotate freely around a shared point.
		 * 
		 * @param desc The joint's description.
		 * @return The handle of the new joint.
		 */
		JointHandle AddBallJoint(const BallJointDescription& desc);

		/**
		 * @brief Adds a hinge joint based on the given joint description. Wakes the joined bodies.
		 * 
		 * A hinge joint lets two bodies rotate around a shared axis.
		 * 
		 * @param desc The joint's description.
		 * @return The handle of the new joint.
		 */
		JointHandle AddHingeJoint(const HingeJointDescription& desc);

		/**
		 * @brief Adds a slider joint based on the given joint description. Wakes the joined bodies.
		 * 
		 * A slider joint lets two bodies move along a shared axis.
		 * 
		 * @param desc The joint's description.
		 * @return The handle of the new joint.
		 */
		JointHandle AddSliderJoint(const SliderJointDescription& desc);

		/**
		 * @brief Returns whether a joint with this handle exists in the world.
		 * @param handle The joint's handle.
		 */
		bool JointExists(const JointHandle handle) const;

		/**
		 * @brief Gets a ref for reading and modifying the distance joint.
		 * @param handle The joint's handle.
		 * @pre The joint exists and is a distance joint.
		 */
		DistanceJointRef GetDistanceJointRef(const JointHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the fixed joint.
		 * @param handle The joint's handle.
		 * @pre The joint exists and is a fixed joint.
		 */
		FixedJointRef GetFixedJointRef(const JointHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the ball joint.
		 * @param handle The joint's handle.
		 * @pre The joint exists and is a ball joint.
		 */
		BallJointRef GetBallJointRef(const JointHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the hinge joint.
		 * @param handle The joint's handle.
		 * @pre The joint exists and is a hinge joint.
		 */
		HingeJointRef GetHingeJointRef(const JointHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the slider joint.
		 * @param handle The joint's handle.
		 * @pre The joint exists and is a slider joint.
		 */
		SliderJointRef GetSliderJointRef(const JointHandle handle);

		/**
		 * @brief Removes the joint and wakes the bodies it joined.
		 *
		 * If the joint turned off collisions between its bodies, they collide again.
		 *
		 * @param handle The joint to remove.
		 * @pre The joint exists.
		 */
		void RemoveJoint(const JointHandle handle);

		/**
		 * @brief Gets the number of joints in the world.
		 */
		int GetJointCount() const;

		/**
		 * @brief Calls `f` for every joint.
		 * @tparam F A callable taking a JointHandle as argument.
		 * @param f The function to call. It must not add or remove joints.
		 */
		template <typename F>
		void ForEachJoint(F&& f) const
		{
			joints.ForEach(f);
		}

		/**
		 * @brief Gets the joints that broke in the last step.
		 *
		 * Broken joints aren't removed. Remove them with `RemoveJoint` if needed.
		 *
		 * @return The events, valid until the next step.
		 */
		JointEvents GetJointEvents() const;
		///@}
#pragma endregion

#pragma region Shapes
		/** @name Shapes */
		///@{
		/**
		 * @brief Adds a box shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddBoxShape(const BoxDescription& desc);

		/**
		 * @brief Adds a sphere shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddSphereShape(const SphereDescription& desc);

		/**
		 * @brief Adds a capsule shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddCapsuleShape(const CapsuleDescription& desc);

		/**
		 * @brief Adds a convex hull shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddConvexHullShape(const ConvexHullDescription& desc);

		/**
		 * @brief Adds a triangle mesh shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddTriangleMeshShape(const TriangleMeshDescription& desc);

		/**
		 * @brief Adds a height field shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddHeightFieldShape(const HeightFieldDescription& desc);

		/**
		 * @brief Adds a softbody particles shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddSoftbodyParticlesShape(const SoftbodyParticlesShapeDescription& desc);

		/**
		 * @brief Adds a softbody segments shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddSoftbodySegmentsShape(const SoftbodySegmentsShapeDescription& desc);

		/**
		 * @brief Adds a softbody triangles shape. Attach it to bodies or the world with AddCollider.
		 * @param desc The shape's description.
		 * @return The handle of the new shape.
		 */
		ShapeHandle AddSoftbodyTrianglesShape(const SoftbodyTrianglesShapeDescription& desc);

		/**
		 * @brief Returns whether a shape with this handle exists in the world, whatever its type.
		 *
		 * Slower than the other exists checks, so avoid calling it often.
		 *
		 * @param handle The shape's handle.
		 */
		bool ShapeExists(const ShapeHandle handle) const;

		/**
		 * @brief Gets a ref for reading and modifying the box shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a box shape.
		 */
		BoxShapeRef GetBoxShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the sphere shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a sphere shape.
		 */
		SphereShapeRef GetSphereShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the capsule shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a capsule shape.
		 */
		CapsuleShapeRef GetCapsuleShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the convex hull shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a convex hull shape.
		 */
		ConvexHullShapeRef GetConvexHullShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the triangle mesh shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a triangle mesh shape.
		 */
		TriangleMeshShapeRef GetTriangleMeshShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the height field shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a height field shape.
		 */
		HeightFieldShapeRef GetHeightFieldShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the softbody particles shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a softbody particles shape.
		 */
		SoftbodyParticlesShapeRef GetSoftbodyParticlesShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the softbody segments shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a softbody segments shape.
		 */
		SoftbodySegmentsShapeRef GetSoftbodySegmentsShapeRef(const ShapeHandle handle);

		/**
		 * @brief Gets a ref for reading and modifying the softbody triangles shape.
		 * @param handle The shape's handle.
		 * @pre The shape exists and is a softbody triangles shape.
		 */
		SoftbodyTrianglesShapeRef GetSoftbodyTrianglesShapeRef(const ShapeHandle handle);

		/**
		 * @brief Removes the shape.
		 *
		 * A shape still used by a collider isn't removed and reports an error.
		 * To remove it, remove the colliders using it first.
		 *
		 * @param handle The shape to remove.
		 * @pre The shape exists.
		 */
		void RemoveShape(const ShapeHandle handle);
		///@}
#pragma endregion

#pragma region Surface Materials
		/** @name Surface materials */
		///@{
		/**
		 * @brief Adds a surface material. Assign it to colliders through their description or ref.
		 * @param desc The material's description.
		 * @return The handle of the new material.
		 */
		SurfaceMaterialHandle AddSurfaceMaterial(const SurfaceMaterialDescription& desc);

		/**
		 * @brief Returns whether a surface material with this handle exists in the world.
		 *
		 * Slower than the other exists checks, so avoid calling it often.
		 *
		 * @param handle The material's handle.
		 */
		bool SurfaceMaterialExists(const SurfaceMaterialHandle handle) const;

		/**
		 * @brief Replaces the material's values. Every collider using it is affected from the next step.
		 * @param handle The material to change.
		 * @param desc The new description.
		 * @pre The material exists.
		 * @note Sleeping colliders use the new values once they wake up.
		 */
		void UpdateSurfaceMaterial(const SurfaceMaterialHandle handle, const SurfaceMaterialDescription& desc);

		/**
		 * @brief Removes the surface material.
		 * @param handle The material to remove.
		 * @pre The material exists, isn't the default material and no collider uses it.
		 */
		void RemoveSurfaceMaterial(const SurfaceMaterialHandle handle);

		/**
		 * @brief Gets the material's current values.
		 * @param handle The material's handle.
		 * @return A copy of the material's description.
		 * @pre The material exists.
		 */
		SurfaceMaterialDescription GetSurfaceMaterialDescription(const SurfaceMaterialHandle handle);
		///@}
#pragma endregion

#pragma region Colliders
		/** @name Colliders, contacts and triggers */
		///@{
		/**
		 * @brief Adds a collider: a shape attached to a body, or to the world when it has no body.
		 *
		 * Wakes its body, or the bodies around a world collider. On a rigidbody, the automatic mass,
		 * center of mass and inertia are recomputed.
		 *
		 * @param desc The collider's description.
		 * @return The handle of the new collider.
		 */
		ColliderHandle AddCollider(const ColliderDescription& desc);

		/**
		 * @brief Returns whether a collider with this handle exists in the world.
		 * @param handle The collider's handle.
		 */
		bool ColliderExists(const ColliderHandle handle) const;

		/**
		 * @brief Gets a ref for reading and changing the collider.
		 * @param handle The collider's handle. The ref is invalid if the collider doesn't exist.
		 */
		ColliderRef GetColliderRef(ColliderHandle handle);

		/**
		 * @brief Calls `f` for every collider.
		 * @tparam F A callable taking a ColliderHandle.
		 * @param f The function to call. It must not add or remove colliders.
		 */
		template <typename F>
		void ForEachCollider(F&& f) const
		{
			colliders.ForEach(f);
		}

		/**
		 * @brief Turns collisions between two colliders off or back on. Wakes both owners.
		 * @param a The first collider.
		 * @param b The second collider.
		 * @param ignore `true` to stop them colliding, `false` to let them collide again.
		 * @pre Both colliders exist.
		 */
		void IgnoreCollision(const ColliderHandle a, const ColliderHandle b, bool ignore = true);

		/**
		 * @brief Removes the collider. Its shape is kept.
		 *
		 * Wakes its body, or the bodies around a world collider. On a rigidbody, the automatic mass,
		 * center of mass and inertia are recomputed.
		 *
		 * @param handle The collider to remove.
		 * @pre The collider exists.
		 */
		void RemoveCollider(const ColliderHandle handle);

		/**
		 * @brief Gets the contacts that began or ended in the last step.
		 * @return The events, valid until the next step.
		 */
		ContactEvents GetContactEvents() const;

		/**
		 * @brief Gets the number of contact points between two colliders at the end of the last step.
		 * @param a The first collider.
		 * @param b The second collider.
		 * @return The number of points, or 0 if they aren't touching or a collider doesn't exist.
		 */
		int GetContactPointCount(ColliderHandle a, ColliderHandle b) const;

		/**
		 * @brief Gets the contact points between two colliders at the end of the last step.
		 * @param a The first collider.
		 * @param b The second collider.
		 * @param[out] outPoints The array to fill.
		 * @param capacity How many contact points to place into 'outPoints'. Use GetContactPointCount to size the 'outPoints' so that all points are returned.
		 * @return The number of points written, or 0 if they aren't touching or a collider doesn't exist.
		 */
		int GetContactPoints(ColliderHandle a, ColliderHandle b, ContactPointInfo* outPoints, int capacity) const;

		/**
		 * @brief Gets the colliders that entered or left a trigger in the last step.
		 * @return The events, valid until the next step.
		 */
		TriggerEvents GetTriggerEvents() const;

		/**
		 * @brief Gets the colliders that were inside the given trigger collider at the end of the last step, sorted by handle.
		 * @param trigger The trigger collider.
		 * @return The colliders, valid until the next step.
		 * @pre The collider exists and is a trigger.
		 */
		Collections::Span<ColliderHandle> GetTriggerOverlaps(ColliderHandle trigger) const;

		/**
		 * @brief Gets the number of the visitor's elements inside the trigger now.
		 *
		 * Runs the same test as GetTriggerElements, so call that directly if you need the elements.
		 *
		 * @param trigger The trigger collider.
		 * @param visitor The collider inside it. Only softbody colliders have elements for now.
		 * @return The number of elements, or 0 if a collider doesn't exist or the visitor isn't a softbody collider.
		 */
		int GetTriggerElementCount(ColliderHandle trigger, ColliderHandle visitor);

		/**
		 * @brief Gets the visitor's elements (particles, segments or triangles) inside the trigger now.
		 * @param trigger The trigger collider.
		 * @param visitor The collider inside it. Only softbody colliders have elements for now.
		 * @param[out] outElements The array to fill. Indices are the shape's own.
		 * @param capacity The size of `outElements`.
		 * @return The number of elements written.
		 */
		int GetTriggerElements(ColliderHandle trigger, ColliderHandle visitor, TriggerElement* outElements, int capacity);

		/**
		 * @brief Gets the visitor's elements (particles, segments or triangles) inside the trigger now.
		 * @param trigger The trigger collider.
		 * @param visitor The collider inside it. Only softbody colliders have elements for now.
		 * @param[out] outElements The elements are appended. It isn't cleared first. Indices are the shape's own.
		 * @return The number of elements appended.
		 */
		int GetTriggerElements(ColliderHandle trigger, ColliderHandle visitor, std::vector<TriggerElement>& outElements);
		///@}
#pragma endregion

#pragma region Forces
		/** @name Forces */
		///@{
		/**
		 * @brief Performs an explosion, pushing the bodies in the explosion's reach away.
		 *
		 * Applied as an impulse, so velocities change at once. Wakes the bodies it pushes.
		 *
		 * @param explosion The explosion's center, reach, strength and layers.
		 */
		void Explode(const Explosion& explosion);

		/**
		 * @brief Adds a force field: a region that pushes or pulls the bodies inside it every step.
		 *
		 * Wakes the sleeping bodies it covers.
		 *
		 * @param desc The field's description.
		 * @return The handle of the new field.
		 */
		ForceFieldHandle AddForceField(const ForceFieldDescription& desc);

		/**
		 * @brief Returns whether a force field with this handle exists in the world.
		 * @param handle The field's handle.
		 */
		bool ForceFieldExists(ForceFieldHandle handle) const;

		/**
		 * @brief Gets a ref for reading and modifying the force field.
		 * @param handle The field's handle. The ref is invalid if the field doesn't exist.
		 */
		ForceFieldRef GetForceFieldRef(ForceFieldHandle handle);

		/**
		 * @brief Gets the field's current values.
		 * @param handle The field's handle.
		 * @return A copy of the field's description.
		 * @pre The field exists.
		 */
		ForceFieldDescription GetForceFieldDescription(ForceFieldHandle handle) const;

		/**
		 * @brief Removes the force field and wakes the sleeping bodies it covered.
		 * @param handle The field to remove.
		 * @pre The field exists.
		 */
		void RemoveForceField(ForceFieldHandle handle);
		///@}
#pragma endregion

#pragma region Queries
		/** @name Queries */
		///@{
		/**
		 * @brief Finds the nearest collider hit by the ray.
		 * @param ray The ray, in world space. Hits are found up to its distance.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The nearest hit. Only written if there is one.
		 * @return `true` if the ray hit a collider.
		 */
		bool Raycast(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit);

		/**
		 * @brief Finds whether the ray hits any collider, stopping at the first hit found.
		 *
		 * Faster than Raycast, but the hit isn't necessarily the nearest.
		 * @param ray The ray, in world space. Hits are found up to its distance.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The first hit found. Only written if there is one.
		 * @return `true` if the ray hit a collider.
		 */
		bool RaycastAny(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult& hit);

		/**
		 * @brief Finds the nearest hits along the ray, sorted nearest first.
		 * @param ray The ray, in world space. Hits are found up to its distance.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outHits The array to fill.
		 * @param capacity The size of `outHits`. With more hits than this, only the nearest are kept.
		 * @return The number of hits written.
		 */
		int RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, RaycastResult* outHits, const int capacity);

		/**
		 * @brief Finds every hit along the ray, sorted nearest first.
		 * @param ray The ray, in world space. Hits are found up to its distance.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hits The hits are appended. It isn't cleared first.
		 * @return The number of hits appended.
		 */
		int RaycastAll(const Math::Ray& ray, const LayerMask layerMask, bool hitTriggers, std::vector<RaycastResult>& hits);

		/**
		 * @brief Moves a sphere along the path and finds the nearest collider it hits.
		 * @param sphere The sphere to move.
		 * @param path Where the sphere's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The nearest hit. Only written if there is one.
		 * @return `true` if the sphere hit a collider.
		 */
		bool Spherecast(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		/**
		 * @brief Moves a sphere along the path and finds whether it hits any collider, stopping at the first hit found.
		 *
		 * Faster than Spherecast, but the hit isn't necessarily the nearest.
		 * @param sphere The sphere to move.
		 * @param path Where the sphere's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The first hit found. Only written if there is one.
		 * @return `true` if the sphere hit a collider.
		 */
		bool SpherecastAny(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		/**
		 * @brief Moves a sphere along the path and finds every hit, sorted nearest first.
		 * @param sphere The sphere to move.
		 * @param path Where the sphere's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hits The hits are appended. It isn't cleared first.
		 * @return The number of hits appended.
		 */
		int SpherecastAll(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits);

		/**
		 * @brief Moves a sphere along the path and finds the nearest hits, sorted nearest first.
		 * @param sphere The sphere to move.
		 * @param path Where the sphere's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outHits The array to fill.
		 * @param capacity The size of `outHits`. With more hits than this, only the nearest are kept.
		 * @return The number of hits written.
		 */
		int SpherecastAll(const SphereDescription& sphere, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult* outHits, const int capacity);

		/**
		 * @brief Moves a capsule along the path and finds the nearest collider it hits.
		 * @param capsule The capsule to move.
		 * @param rotation The capsule's rotation while it moves.
		 * @param path Where the capsule's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The nearest hit. Only written if there is one.
		 * @return `true` if the capsule hit a collider.
		 */
		bool Capsulecast(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		/**
		 * @brief Moves a capsule along the path and finds whether it hits any collider, stopping at the first hit found.
		 *
		 * Faster than Capsulecast, but the hit isn't necessarily the nearest.
		 * @param capsule The capsule to move.
		 * @param rotation The capsule's rotation while it moves.
		 * @param path Where the capsule's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The first hit found. Only written if there is one.
		 * @return `true` if the capsule hit a collider.
		 */
		bool CapsulecastAny(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		/**
		 * @brief Moves a capsule along the path and finds every hit, sorted nearest first.
		 * @param capsule The capsule to move.
		 * @param rotation The capsule's rotation while it moves.
		 * @param path Where the capsule's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hits The hits are appended. It isn't cleared first.
		 * @return The number of hits appended.
		 */
		int CapsulecastAll(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits);

		/**
		 * @brief Moves a capsule along the path and finds the nearest hits, sorted nearest first.
		 * @param capsule The capsule to move.
		 * @param rotation The capsule's rotation while it moves.
		 * @param path Where the capsule's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outHits The array to fill.
		 * @param capacity The size of `outHits`. With more hits than this, only the nearest are kept.
		 * @return The number of hits written.
		 */
		int CapsulecastAll(const CapsuleDescription& capsule, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
			ShapecastResult* outHits, const int capacity);

		/**
		 * @brief Moves a box along the path and finds the nearest collider it hits.
		 * @param box The box to move.
		 * @param rotation The box's rotation while it moves.
		 * @param path Where the box's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The nearest hit. Only written if there is one.
		 * @return `true` if the box hit a collider.
		 */
		bool Boxcast(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		/**
		 * @brief Moves a box along the path and finds whether it hits any collider, stopping at the first hit found.
		 *
		 * Faster than Boxcast, but the hit isn't necessarily the nearest.
		 * @param box The box to move.
		 * @param rotation The box's rotation while it moves.
		 * @param path Where the box's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hit The first hit found. Only written if there is one.
		 * @return `true` if the box hit a collider.
		 */
		bool BoxcastAny(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		/**
		 * @brief Moves a box along the path and finds every hit, sorted nearest first.
		 * @param box The box to move.
		 * @param rotation The box's rotation while it moves.
		 * @param path Where the box's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] hits The hits are appended. It isn't cleared first.
		 * @return The number of hits appended.
		 */
		int BoxcastAll(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits);

		/**
		 * @brief Moves a box along the path and finds the nearest hits, sorted nearest first.
		 * @param box The box to move.
		 * @param rotation The box's rotation while it moves.
		 * @param path Where the box's center starts, its direction and how far it moves, in world space.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outHits The array to fill.
		 * @param capacity The size of `outHits`. With more hits than this, only the nearest are kept.
		 * @return The number of hits written.
		 */
		int BoxcastAll(const BoxDescription& box, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
			ShapecastResult* outHits, const int capacity);

		/**
		 * @brief Finds every collider overlapping the sphere.
		 * @param sphere The sphere.
		 * @param worldPose Where the sphere is in the world.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outResult The colliders are appended. It isn't cleared first.
		 * @return The number of colliders appended.
		 */
		int OverlapSphere(const SphereDescription& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult);

		/**
		 * @brief Finds the colliders overlapping the sphere, up to `capacity` of them, in no particular order.
		 * @param sphere The sphere.
		 * @param worldPose Where the sphere is in the world.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outColliders The array to fill.
		 * @param capacity The size of `outColliders`. The search stops once it's full.
		 * @return The number of colliders written.
		 */
		int OverlapSphere(const SphereDescription& sphere, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity);

		/**
		 * @brief Finds every collider overlapping the capsule.
		 * @param capsule The capsule.
		 * @param worldPose Where the capsule is in the world.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outResult The colliders are appended. It isn't cleared first.
		 * @return The number of colliders appended.
		 */
		int OverlapCapsule(const CapsuleDescription& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult);

		/**
		 * @brief Finds the colliders overlapping the capsule, up to `capacity` of them, in no particular order.
		 * @param capsule The capsule.
		 * @param worldPose Where the capsule is in the world.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outColliders The array to fill.
		 * @param capacity The size of `outColliders`. The search stops once it's full.
		 * @return The number of colliders written.
		 */
		int OverlapCapsule(const CapsuleDescription& capsule, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity);

		/**
		 * @brief Finds every collider overlapping the box.
		 * @param box The box.
		 * @param worldPose Where the box is in the world.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outResult The colliders are appended. It isn't cleared first.
		 * @return The number of colliders appended.
		 */
		int OverlapBox(const BoxDescription& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult);

		/**
		 * @brief Finds the colliders overlapping the box, up to `capacity` of them, in no particular order.
		 * @param box The box.
		 * @param worldPose Where the box is in the world.
		 * @param layerMask The layers to test against.
		 * @param hitTriggers Whether trigger colliders are hit.
		 * @param[out] outColliders The array to fill.
		 * @param capacity The size of `outColliders`. The search stops once it's full.
		 * @return The number of colliders written.
		 */
		int OverlapBox(const BoxDescription& box, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity);
		///@}
#pragma endregion

#pragma region Sleeping
		/** @name Sleeping */
		///@{
		/**
		 * @brief Gets the number of sleeping islands: groups of touching or joined bodies that sleep together.
		 */
		int GetSleepingIslandCount() const;

		/**
		 * @brief Gets the number of sleeping rigidbodies and softbodies.
		 */
		int GetSleepingBodyCount() const;

		/**
		 * @brief Wakes every sleeping body.
		 */
		void WakeAll();
		///@}
#pragma endregion

#pragma region Debug & Statistics
		/** @name Debug and statistics */
		///@{
		/**
		 * @brief Gets the number of rigidbodies and softbodies in the world, awake and asleep.
		 */
		int GetBodyCount() const;

		/**
		 * @brief Gets how the rigid contacts were found and updated in the last step: added, removed, updated and reused.
		 * @return The stats, updated by every step.
		 */
		const ContactPairCacheStats& GetContactCacheStats() const;

		/**
		 * @brief Gets how the awake rigid contacts were grouped for the parallel solve in the last step.
		 * @return The stats, updated by every step.
		 */
		const SolverColorStats& GetSolverColorStats() const;

		/**
		 * @brief Draws the world through the renderer, as the settings say.
		 * @param renderer Receives the lines, shapes and points to draw.
		 * @param settings What to draw and in which colors.
		 * @warning Call it between steps, not during one.
		 */
		void DebugDraw(DebugRenderer& renderer, const DebugDrawSettings& settings) const;
		///@}
#pragma endregion

	private:
		PhysicsWorldConfiguration config;
		PhysicsWorldOptions options;

		float lastTimeStep = 1.0f / 60.0f;

		// Body Collections
		SoftbodyCollection softbodies;
		RigidbodyCollection rigidbodies;

		// Joint Collection
		JointCollection joints;

		// Collisions
		ShapeCollection shapes;
		ColliderCollection colliders;
		BroadPhase broadPhase;
		NarrowPhase narrowPhase;
		ContactPairCache contactCache;
		ContactConstraintCollection contactConstraints;
		SurfaceMaterialCollection surfaceMaterials;
		CollisionFilter collisionFilter;
		TriggerSystem triggers;

		// Forces 
		ForceFieldCollection forceFields;

		// Solving
		XPBDSolver solver;

		// Sleeping
		ActivityManager activityManager;

		// Multithreading
		Quanta::Collections::ThreadPool threadPool;

		// ------ Input checks (PhysicsWorldValidation.cpp): asserts only, empty without QT_ENABLE_DIAGNOSTICS ------
		void ValidateOptions() const;
		void ValidateConfiguration() const;
		void Validate(const RigidbodyDescription& desc, const Math::Pose& spawnPose) const;
		void Validate(const SoftbodyDescription& desc, const Math::Pose& spawnPose) const;
		void ValidateJointBodies(const RigidbodyHandle body, const RigidbodyHandle connectedBody, const Math::Pose& anchor, const Math::Pose& connectedAnchor, float compliance) const;
		void Validate(const DistanceJointDescription& desc);
		void Validate(const FixedJointDescription& desc) const;
		void Validate(const BallJointDescription& desc) const;
		void Validate(const HingeJointDescription& desc) const;
		void Validate(const SliderJointDescription& desc) const;
		void Validate(const BoxDescription& desc) const;
		void Validate(const SphereDescription& desc) const;
		void Validate(const CapsuleDescription& desc) const;
		void Validate(const TriangleMeshDescription& desc) const;
		void Validate(const HeightFieldDescription& desc) const;
		void Validate(const SoftbodyParticlesShapeDescription& desc);
		void Validate(const SoftbodySegmentsShapeDescription& desc);
		void Validate(const SoftbodyTrianglesShapeDescription& desc);
		void Validate(const SurfaceMaterialDescription& desc) const;
		void Validate(const ColliderDescription& desc) const;
		void Validate(const ForceFieldDescription& desc) const;
		void Validate(const Math::Ray& ray) const;
		void Validate(const Sphere& sphere, const Math::Pose& pose) const;
		void Validate(const Box& box, const Math::Pose& pose) const;
		void Validate(const Capsule& capsule, const Math::Pose& pose) const;
		void Validate(const ConvexHullDescription& desc) const;

		// ------ Feedback logs for legal but surprising input (PhysicsWorldValidation.cpp): empty without QT_ENABLE_DIAGNOSTICS ------
		void WarnIfJointCantMove(const RigidbodyHandle body, const RigidbodyHandle connectedBody, const char* jointType) const;
		void WarnIfJointCantMove(const DistanceJointDescription& desc);
		void WarnIfStaticShapeOnDynamicBody(const OwnerHandle owner, const ShapeHandle shape, const bool isTrigger) const;
		void ErrorIfInUse(const ShapeHandle shape) const;
		void ErrorIfInUse(const SurfaceMaterialHandle material) const;

		// ------ Colliders -------
		// The filter allows more for these: they look for pairs again next step.
		void MarkForPairSearch(const ColliderHandle collider);

		void MarkForPairSearch(const OwnerHandle owner);

		// Every collider searches its pairs again. Used when the collision matrix changes: blocked pairs end on their own, allowed ones are found here.
		void MarkAllForPairSearch();

		// Removes the contacts of every collider of the body.
		// They will be regenerated at next time step if the object still collides.
		void RemoveContactsOf(const RigidbodyHandle body);

		// Removes the collider's contacts and wakes the bodies it touched, which restarts their sleep timers.
		// Otherwise a still body that loses its support would sleep in place while in mid-air.
		void RemoveContactsOf(const ColliderHandle collider);

		// Removes a body's joints and colliders, before the body itself is removed.
		void RemoveAttachedJointsAndColliders(std::vector<JointHandle> attachedJoints, std::vector<ColliderHandle> attachedColliders);

		// The collider that alone uses the shape. Invalid when the shape is shared or unused.
		// Scans the colliders once if the owner isn't known (the shape went from shared to one user).
		ColliderHandle FindShapeOwner(const ShapeHandle shape);

		// After a collider's shape changed in place: its bounds, its body's automatic mass properties, its contacts, and waking.
		void OnColliderShapeChanged(const ColliderHandle handle);

		// Calls f(element) for each of the visitor's elements inside the trigger: return false to stop.
		template <typename F>
		void ForEachTriggerElement(ColliderHandle trigger, ColliderHandle visitor, F&& f);

		// Writes up to 'capacity' points of the contact.
		// Returns the number written.
		int ReadContactPoints(ContactConstraintHandle handle, ColliderHandle a, ColliderHandle b, ContactPointInfo* outPoints, int capacity) const;

		// Writes up to 'capacity' points of a soft pair's record.
		// Returns the number written.
		int ReadSoftContactPoints(ContactConstraintHandle handle, ColliderPair pair, ContactPointInfo* outPoints, int capacity) const;

		// ------ Queries ------
		bool RaycastCollider(const Math::Ray& r, const ColliderHandle colHandle, const Collider& col, RaycastResult& hit);

		template <typename T>
		bool OverlapCollider(const T& shape, const Math::Pose& shapePose, const ColliderHandle colHandle, const Collider& col)
		{
			const Math::Pose worldPose = colliders.worldPose[colHandle];

			// Test against rigid shape
			if (col.owner.GetOwnerType() == OwnerType::Rigidbody || col.owner.GetOwnerType() == OwnerType::None)
			{
				return Overlap(shape, shapePose, col.shape, worldPose, shapes);
			}

			// Test against dynamic shape
			else
			{
				return OverlapDynamic(shape, shapePose, col.shape, shapes);
			}
		}

		// Casts the ray against every collider it may hit, and calls onHit for each actual hit.
		// onHit returns the distance to keep searching up to: the same value to keep everything,
		// a shorter one to only accept nearer hits, or a negative one to stop.
		template <typename OnHit>
		void RaycastQuery(const Math::Ray& ray, const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit);

		// Sweeps the shape along the path against every collider it may hit, and calls onHit for each actual hit.
		// onHit returns the distance to keep searching up to: the same value to keep everything,
		// a shorter one to only accept nearer hits, or a negative one to stop.
		template <typename T, typename OnHit>
		void ShapecastQuery(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path,
			const LayerMask& layerMask, bool hitTriggers, OnHit&& onHit);

		// Calls onHit(collider) for each collider overlapping the shape, while it returns true.
		template <typename T, typename F>
		void OverlapQuery(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, F&& onHit);

		// Appends every overlapping collider.
		template <typename T>
		int OverlapAll(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, std::vector<ColliderHandle>& outResult);

		// Writes up to 'capacity' overlapping colliders, stopping once full.
		template <typename T>
		int OverlapAll(const T& shape, const Math::Pose& worldPose, const LayerMask layerMask, bool hitTriggers, ColliderHandle* outColliders, const int capacity);

		// Keeps the nearest 'capacity' hits in 'hits', nearest first.
		// Returns the distance the query still has to search: the farthest kept hit once the buffer is full.
		template <typename T>
		static float InsertNearest(T* hits, int& count, const int capacity, const T& hit, const float maxDistance);

		// Closest hit.
		template <typename T>
		bool ShapecastClosest(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		// Any hit: stop at the first.
		template <typename T>
		bool ShapecastAnyHit(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, ShapecastResult& hit);

		// Appends every hit, the appended ones nearest first.
		// Returns the number added.
		template <typename T>
		int ShapecastAllHits(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers, std::vector<ShapecastResult>& hits);

		// Writes up to 'capacity' hits, nearest first.
		template <typename T>
		int ShapecastAllHits(const T& shape, const Math::Quaternion& rotation, const Math::Ray& path, const LayerMask layerMask, bool hitTriggers,
			ShapecastResult* outHits, const int capacity);

		// Refreshes softbody colliders moved since the last step, so queries see them where they are now.
		void RefreshSoftbodyCollidersForQueries();

		// ------ Sleeping -------
		void MarkToWake(RigidbodyHandle handle);

		void MarkToWake(SoftbodyHandle handle);

		void MarkToWake(OwnerHandle handle);

		// Marks both bodies of a joint. The world end is ignored.
		void MarkJointBodiesToWake(JointHandle handle);

		// Marks all bodies overlapping the given collider's bounds.
		void MarkToWakeAroundCollider(ColliderHandle handle);

		// Marks the sleeping bodies in a field's region, on the layers it affects.
		void MarkToWakeInRegion(const ForceFieldDescription& desc);
	};
}
