#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	/**
	 * @brief Describes a shape made of spheres placed on softbody particles.
	 *
	 * Add it with PhysicsWorld::AddSoftbodyParticlesShape, then attach it to the same softbody with a collider.
	 * @ingroup Shapes
	 */
	struct SoftbodyParticlesShapeDescription
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyParticles;

		SoftbodyHandle body;			///< The softbody the particles belong to.
		float particleRadius;			///< The radius of the spheres. Must be positive.
		bool selfCollision = false;		///< Whether the particles collide with each other.

		std::vector<uint32_t> particles;	///< The particles' indices. Empty uses all of them.

		/**
		 * @brief Describes a shape with spheres placed on all the softbody's particles.
		 * @param body The softbody.
		 * @param particleRadius The spheres' radius. Must be positive.
		 * @param selfCollision Whether the particles collide with each other.
		 */
		SoftbodyParticlesShapeDescription(SoftbodyHandle body, float particleRadius, bool selfCollision = false)
			:body(body), particleRadius(particleRadius), particles(), selfCollision(selfCollision)
		{}

		/**
		 * @brief Describes a shape with spheres placed on the given particles of the softbody.
		 * 
		 * Use it with the SoftbodyBuildOutput::surfaceParticles generated from a VolumetricSoftbodyBuilder to place
		 * sphere colliders only on the particles that are on the body's surface.
		 * 
		 * @param body The softbody.
		 * @param particleIndices The particles' indices. Empty uses all of them.
		 * @param particleRadius The spheres' radius. Must be positive.
		 * @param selfCollision Whether the particles collide with each other.
		 */
		SoftbodyParticlesShapeDescription(SoftbodyHandle body, const std::vector<uint32_t>& particleIndices, float particleRadius, bool selfCollision = false)
			:body(body), particleRadius(particleRadius), particles(particleIndices), selfCollision(selfCollision)
		{}
	};
}