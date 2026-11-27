#pragma once

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	struct SoftbodyTrianglesShapeDescription
	{
		static constexpr ShapeType Type = ShapeType::SoftbodyTriangles;

		SoftbodyHandle body;
		float contactRadius = -1.0f;        // The surface's thickness. -1.0f for automatic
		bool selfCollision = false;
		bool doubleSided = false;
		std::vector<uint32_t> triangles;    // 3 particle indices each, wound outwards. Empty: the body's surface

		/// <summary>
		/// A dynamic shape with the surface triangles of the given softbody.
		/// </summary>
		/// <param name="body">The softbody to get triangles from.</param>
		/// <param name="contactRadius">The triangle thickness. Use -1.0f for automatic thickness.</param>
		/// <param name="selfCollision">Whether collision should happen, between the primitives of this shape.</param>
		/// <param name="doubleSided">Whether the triangles should collide from both sides or not.</param>
		SoftbodyTrianglesShapeDescription(SoftbodyHandle body, float contactRadius = -1.0f, bool selfCollision = false, bool doubleSided = false)
			: body(body), contactRadius(contactRadius), selfCollision(selfCollision), doubleSided(doubleSided)
		{}

		/// <summary>
		/// A dynamic shape with the given triangles of the given softbody.
		/// </summary>
		/// <param name="body"></param>
		/// <param name="triangles">The softbody to get triangles from.</param>
		/// <param name="contactRadius">The triangle thickness. Use -1.0f for automatic thickness.</param>
		/// <param name="selfCollision">Whether collision should happen, between the primitives of this shape.</param>
		/// <param name="doubleSided">Whether the triangles should collide from both sides or not.</param>
		SoftbodyTrianglesShapeDescription(SoftbodyHandle body, const std::vector<uint32_t>& triangles, float contactRadius = -1.0f, bool selfCollision = false, bool doubleSided = false)
			: body(body), contactRadius(contactRadius), selfCollision(selfCollision), triangles(triangles), doubleSided(doubleSided)
		{}
	};
}