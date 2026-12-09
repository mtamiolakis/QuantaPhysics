#pragma once

#include <QUANTA_API.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/ForceFieldHandle.h>
#include <Quanta/Forces/ForceFieldDescription.h>

namespace Quanta
{
	class PhysicsWorld;

	/**
	 * @brief Reads and modifies a force field in a world. Get one from PhysicsWorld::GetForceFieldRef.
	 *
	 * Setters wake the bodies in the field's region.
	 * A ref pairs the field's handle with its world. It's cheap to copy and doesn't own the field.
	 * When the field doesn't exist, getters return a default value and setters do nothing.
	 * @ingroup Forces
	 */
	class QUANTA_API ForceFieldRef
	{
	private:
		ForceFieldHandle handle;
		PhysicsWorld* physicsWorld;

		ForceFieldDescription& GetField() const;
		void WakeRegion() const;

	public:
		/** @brief Creates an invalid ref. */
		ForceFieldRef();

		/**
		 * @brief Creates a ref to the field. Prefer PhysicsWorld::GetForceFieldRef.
		 * @param handle The field's handle.
		 * @param physicsWorld The world the field is in.
		 */
		ForceFieldRef(ForceFieldHandle handle, PhysicsWorld* physicsWorld);

		/** @brief Returns whether the ref points to an existing force field. */
		bool IsValid() const;

		/** @brief Gets the field's handle. */
		ForceFieldHandle GetHandle() const;

		/** @brief Gets the field's whole description. */
		ForceFieldDescription GetDescription() const;

		/** @brief Replaces the field's whole description. */
		void SetDescription(const ForceFieldDescription& desc) const;

		/** @brief Gets the region's pose in world space: its center, and the frame of directional effects. */
		Math::Pose GetPose() const;

		/** @brief Moves and turns the region. */
		void SetPose(const Math::Pose& pose) const;

		/** @brief Gets the region's center, in world space. */
		Math::Vector3 GetPosition() const;

		/** @brief Moves the region, keeping its rotation. */
		void SetPosition(const Math::Vector3& position) const;

		/** @brief Gets the region's rotation, in world space. */
		Math::Quaternion GetRotation() const;

		/** @brief Rotates the region, keeping its position. */
		void SetRotation(const Math::Quaternion& rotation) const;

		/** @brief Gets the region. */
		FieldRegion GetRegion() const;

		/** @brief Sets the region. */
		void SetRegion(const FieldRegion& region) const;

		/** @brief Gets the effect. */
		FieldEffect GetEffect() const;

		/** @brief Sets the effect. */
		void SetEffect(const FieldEffect& effect) const;

		/** @brief Gets how the strength fades towards the region's edge. */
		FieldFalloff GetFalloff() const;

		/** @brief Sets how the strength fades towards the region's edge. */
		void SetFalloff(FieldFalloff falloff) const;

		/** @brief Gets the layers the field affects. */
		LayerMask GetLayerMask() const;

		/** @brief Sets the layers the field affects. */
		void SetLayerMask(LayerMask layerMask) const;
	};
}