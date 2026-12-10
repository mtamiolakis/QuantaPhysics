#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/LayerMask.h>
#include <Quanta/Forces/FluidFlow.h>
#include <Quanta/Shapes/SphereDescription.h>
#include <Quanta/Shapes/BoxDescription.h>
#include <Quanta/Diagnostics/Assert.h>

#include <cmath>
#include <cfloat>

namespace Quanta
{
	/**
	 * @brief The region where a force field acts. Create one with Infinite, Sphere or Box.
	 * @ingroup Forces
	 */
	struct FieldRegion
	{
		/** @brief The region's shape. */
		enum class Type
		{
			Infinite,	///< Everywhere.
			Sphere,		///< Inside a sphere.
			Box			///< Inside a box.
		};

	private:
		friend class ForceFieldRef;

		Type type = Type::Infinite;
		Math::Pose pose = Math::Pose::Identity();
		Math::Vector3 halfExtents = Math::Vector3::Zero();
		float radius = 0.0f;

	public:

		/**
		 * @brief Creates a region that covers everything.
		 * @param rotation The region's rotation, which turns directional effects.
		 */
		static FieldRegion Infinite(const Math::Quaternion& rotation = Math::Quaternion::Identity())
		{
			FieldRegion region;
			region.pose.rotation = rotation;
			return region;
		}

		/**
		 * @brief Creates a sphere region.
		 * @param center The center, in world space.
		 * @param sphere The sphere.
		 */
		static FieldRegion Sphere(const Math::Vector3& center, const SphereDescription& sphere)
		{
			FieldRegion region;
			region.type = Type::Sphere;
			region.pose.position = center;
			region.radius = sphere.radius;
			return region;
		}

		/**
		 * @brief Creates a box region.
		 * @param pose The box's center and rotation, in world space.
		 * @param box The box. Its extents are the full size, like a box collider's.
		 */
		static FieldRegion Box(const Math::Pose& pose, const BoxDescription& box)
		{
			FieldRegion region;
			region.type = Type::Box;
			region.pose = pose;
			region.halfExtents = 0.5f * box.extents;
			return region;
		}

		/** @brief Gets the region's shape. */
		Type GetType() const { return type; }

		/** @brief Gets the region's frame, in world space. Directional effects are in this frame. */
		const Math::Pose& GetPose() const { return pose; }

		/**
		 * @brief Gets the sphere's radius.
		 * @pre The region is a sphere.
		 */
		float GetRadius() const
		{
			QT_ASSERT(type == Type::Sphere, "Only sphere regions have a radius");
			return radius;
		}

		/**
		 * @brief Gets the box's full extents.
		 * @pre The region is a box.
		 */
		Math::Vector3 GetExtents() const
		{
			QT_ASSERT(type == Type::Box, "Only box regions have extents");
			return 2.0f * halfExtents;
		}

		/** @brief Computes the region's bounds in world space. Infinite regions cover everything. */
		Math::Bounds ComputeBounds() const
		{
			switch (type)
			{
			case Type::Sphere:
				return Math::Bounds(pose.position, Math::Vector3(radius, radius, radius));
			case Type::Box:
			{
				const Math::Vector3 x = pose.rotation.Rotate(Math::Vector3(halfExtents.x, 0.0f, 0.0f));
				const Math::Vector3 y = pose.rotation.Rotate(Math::Vector3(0.0f, halfExtents.y, 0.0f));
				const Math::Vector3 z = pose.rotation.Rotate(Math::Vector3(0.0f, 0.0f, halfExtents.z));
				const Math::Vector3 extent(
					std::abs(x.x) + std::abs(y.x) + std::abs(z.x),
					std::abs(x.y) + std::abs(y.y) + std::abs(z.y),
					std::abs(x.z) + std::abs(y.z) + std::abs(z.z));
				return Math::Bounds(pose.position, extent);
			}
			default:
				return Math::Bounds(Math::Vector3::Zero(), Math::Vector3(0.5f * FLT_MAX, 0.5f * FLT_MAX, 0.5f * FLT_MAX));
			}
		}
	};

	/**
	 * @brief What a force field does to the bodies inside it.
	 * @ingroup Forces
	 */
	struct FieldEffect
	{
		/** @brief The kind of effect. */
		enum class Type
		{
			Force,				///< The same force on every body.
			Acceleration,		///< The same acceleration on every body.
			RadialForce,		///< A force away from the region's center.
			RadialAcceleration,	///< An acceleration away from the region's center.
			Gravity,			///< Replaces the world's gravity.
			RadialGravity,		///< Replaces the world's gravity with gravity away from the region's center.
			Fluid				///< Drag, lift and buoyancy from a fluid.
		};

		Type type = Type::Force;						///< The kind of effect.
		Math::Vector3 vector = Math::Vector3::Zero();	///< Directional effects: the force or acceleration, in the region's frame.
		float strength = 0.0f;							///< Radial effects: the force or acceleration away from the region's center. Negative pulls in.

		/**
		 * @brief Gravity effects only: where gravity fields overlap, the highest priority wins.
		 *
		 * Fields with the same priority add up.
		 */
		int priority = 0;

		FluidFlow flow;			///< Fluid effects only: the fluid. Its velocity is in the region's frame.
		bool buoyancy = true;	///< Fluid effects only: whether the fluid floats what's lighter than it. A box region's top face is the surface; other regions are full.

		/**
		 * @brief Creates an effect that pushes every body with the same force, whatever its mass.
		 * @param force The force, in the region's frame.
		 */
		static FieldEffect Force(const Math::Vector3& force)
		{
			FieldEffect effect;
			effect.vector = force;
			return effect;
		}

		/**
		 * @brief Creates an effect that gives every body the same acceleration, whatever its mass.
		 * @param acceleration The acceleration, in the region's frame.
		 */
		static FieldEffect Acceleration(const Math::Vector3& acceleration)
		{
			FieldEffect effect;
			effect.type = Type::Acceleration;
			effect.vector = acceleration;
			return effect;
		}

		/**
		 * @brief Creates an effect that pushes every body away from the region's center with the same force.
		 * @param strength The force. Negative pulls in.
		 */
		static FieldEffect RadialForce(float strength)
		{
			FieldEffect effect;
			effect.type = Type::RadialForce;
			effect.strength = strength;
			return effect;
		}

		/**
		 * @brief Creates an effect that accelerates every body away from the region's center.
		 * @param strength The acceleration. Negative pulls in.
		 */
		static FieldEffect RadialAcceleration(float strength)
		{
			FieldEffect effect;
			effect.type = Type::RadialAcceleration;
			effect.strength = strength;
			return effect;
		}

		/**
		 * @brief Creates an effect that replaces the world's gravity inside the region. Bodies' gravity scales still apply.
		 * @param gravity The gravity, in the region's frame.
		 * @param priority Where gravity fields overlap, the highest priority wins. Equal priorities add up.
		 */
		static FieldEffect Gravity(const Math::Vector3& gravity, int priority = 0)
		{
			FieldEffect effect;
			effect.type = Type::Gravity;
			effect.vector = gravity;
			effect.priority = priority;
			return effect;
		}

		/**
		 * @brief Creates an effect that replaces the world's gravity with gravity away from the region's center, like a planet's.
		 * @param strength The gravity. Negative pulls in.
		 * @param priority Where gravity fields overlap, the highest priority wins. Equal priorities add up.
		 */
		static FieldEffect RadialGravity(float strength, int priority = 0)
		{
			FieldEffect effect;
			effect.type = Type::RadialGravity;
			effect.strength = strength;
			effect.priority = priority;
			return effect;
		}

		/**
		 * @brief Creates a fluid effect, like wind or water: drag and lift on every collider inside, by its shape.
		 *
		 * Falloff slows the flow towards the region's edge.
		 *
		 * @param flow The fluid. Its velocity is in the region's frame.
		 * @param buoyancy Whether the fluid floats what's lighter than it. A box region's top face is the surface.
		 */
		static FieldEffect Fluid(const FluidFlow& flow, bool buoyancy = true)
		{
			FieldEffect effect;
			effect.type = Type::Fluid;
			effect.flow = flow;
			effect.buoyancy = buoyancy;
			return effect;
		}
	};

	/**
	 * @brief How a force field's strength fades towards its region's edge.
	 * @ingroup Forces
	 */
	enum class FieldFalloff
	{
		None,	///< Full strength everywhere inside.
		Linear	///< Full at the center, zero at the edge. For a box, by the largest ratio of offset to half extent.
	};

	/**
	 * @brief Describes a force field: a region that pushes or pulls the bodies inside it. Pass it to PhysicsWorld::AddForceField.
	 * @ingroup Forces
	 */
	struct ForceFieldDescription
	{
		FieldRegion region;							///< Where the field acts.
		FieldEffect effect;							///< What the field does.
		FieldFalloff falloff = FieldFalloff::None;	///< How the strength fades towards the region's edge.
		LayerMask layerMask = LayerMask::All();		///< The layers it affects.

		/** @brief Creates a field with no effect, everywhere. */
		ForceFieldDescription() = default;

		/**
		 * @brief Creates a field.
		 * @param region Where the field acts.
		 * @param effect What the field does.
		 * @param falloff How the strength fades towards the region's edge.
		 * @param layerMask The layers it affects.
		 */
		ForceFieldDescription(const FieldRegion& region, const FieldEffect& effect, FieldFalloff falloff = FieldFalloff::None, LayerMask layerMask = LayerMask::All())
			: region(region), effect(effect), falloff(falloff), layerMask(layerMask)
		{}
	};
}