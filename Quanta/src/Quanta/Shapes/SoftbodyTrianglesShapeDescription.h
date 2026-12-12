#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	/**
	 * @brief Describes a shape made of a softbody's triangles, thickened by `contactRadius`, for cloth and surfaces.
	 *
	 * Add it with PhysicsWorld::AddSoftbodyTrianglesShape, then attach it to the same softbody with a collider.
	 * ClothBuilder writes the cloth's triangles, and VolumetricSoftbodyBuilder the body's surface, to SoftbodyBuildOutput::shapeIndices.
	 * @ingroup Shapes
	 */
	struct SoftbodyTrianglesShapeDescription
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyTriangles;

		SoftbodyHandle body;				///< The softbody the particles belong to.
		float contactRadius = 0.0f;			///< The surface's thickness. Must be positive.
		bool selfCollision = false;			///< Whether the triangles collide with each other.
		bool doubleSided = false;			///< Whether the triangles collide from both sides, or only from the side they face.
		std::vector<uint32_t> triangles;	///< 3 particle indices per triangle, wound so (b - a) x (c - a) points out. Must not be empty.

		/**
		 * @brief Describes a surface made of the given triangles of the softbody.
		 * @param body The softbody.
		 * @param triangles 3 particle indices per triangle, wound outwards.
		 * @param contactRadius The surface's thickness. Must be positive.
		 * @param selfCollision Whether the triangles collide with each other.
		 * @param doubleSided Whether the triangles collide from both sides.
		 */
		SoftbodyTrianglesShapeDescription(SoftbodyHandle body, const std::vector<uint32_t>& triangles, float contactRadius, bool selfCollision = false, bool doubleSided = false)
			: body(body), contactRadius(contactRadius), selfCollision(selfCollision), doubleSided(doubleSided), triangles(triangles)
		{}
	};
}