#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	/**
	 * @brief Describes a shape made of a softbody's particles, each a sphere of `particleRadius`.
	 *
	 * Add it with PhysicsWorld::AddSoftbodyParticlesShape, then attach it to the same softbody with a collider.
	 * @ingroup Shapes
	 */
	struct SoftbodyParticlesShapeDescription
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyParticles;

		SoftbodyHandle body;
		float particleRadius;
		bool selfCollision = false;

		std::vector<uint32_t> particles;

		/// <summary>
		/// A dynamic shape with all the particles of the given softbody.
		/// </summary>
		/// <param name="body">The softbody to get particles from.</param>
		/// <param name="particleRadius">The particle radius, in metres (positive).</param>
		/// <param name="selfCollision">Whether collision should happen, between the primitives of this shape.</param>
		SoftbodyParticlesShapeDescription(SoftbodyHandle body, float particleRadius, bool selfCollision = false)
			:body(body), particleRadius(particleRadius), particles(), selfCollision(selfCollision)
		{}

		/// <summary>
		/// A dynamic shape with specific particles of the given softbody particles.
		/// </summary>
		/// <param name="body">The softbody to get particles from.</param>
		/// <param name="particleIndices">The particle indices to use.</param>
		/// <param name="particleRadius">The particle radius, in metres (positive).</param>
		/// <param name="selfCollision">Whether collision should happen, between the primitives of this shape.</param>
		SoftbodyParticlesShapeDescription(SoftbodyHandle body, const std::vector<uint32_t>& particleIndices, float particleRadius, bool selfCollision = false)
			:body(body), particleRadius(particleRadius), particles(particleIndices), selfCollision(selfCollision)
		{}
	};
}