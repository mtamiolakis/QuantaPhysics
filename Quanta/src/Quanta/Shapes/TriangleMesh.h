#pragma once

#include <Quanta/Diagnostics/Log.h>

#include <Quanta/Shapes/TriangleMeshDescription.h>
#include <Quanta/Math/Math.h>
#include <Quanta/Collections/BinaryBVH/BinaryBVH.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>

#include <Quanta/Collisions/NarrowPhase/Tests/TriangleFeature.h>

#include <vector>
#include <cstdint>
#include <unordered_map>
#include <cmath>

namespace Quanta
{
	// Static triangle mesh. Degenerate triangles are dropped when it's built, so triangle indices may differ from the description's.
	struct TriangleMesh
	{
		static constexpr ShapeType Type = ShapeType::TriangleMesh;
		static constexpr ShapeCategory Category = ShapeCategory::NonConvex;

		std::vector<Math::Vector3> vertices;        // Local space
		std::vector<uint32_t> indices;              // 3 per triangle
		std::vector<Math::Vector3> normals;         // Per triangle: unit, out of the front face
		std::vector<uint8_t> activeEdges;           // Per triangle: bit e set when edge e (corner e to corner e + 1) is active
		Math::Bounds localBounds;
		float activeEdgeCosThreshold = 0.996195f;

		Collections::BoundingVolumeHierarchy tree;  // Leaf t is triangle t

		TriangleMesh() = default;

		TriangleMesh(const TriangleMeshDescription& desc)
			: vertices(desc.vertices), activeEdgeCosThreshold(std::cos(desc.activeEdgeAngle))
		{
			BuildTriangles(desc.indices);
			FindActiveEdges();
			BuildTree();

			const size_t described = desc.indices.size() / 3;
			if (TriangleCount() == 0)
				QT_LOG_WARNING("Triangle mesh: all %zu triangles are degenerate, so it collides with nothing", described);
			else if ((size_t)TriangleCount() < described)
				QT_LOG_INFO("Triangle mesh: dropped %zu degenerate triangles of %zu", described - (size_t)TriangleCount(), described);
		}

		TriangleMeshDescription ToDescription() const
		{
			TriangleMeshDescription desc;
			desc.vertices = vertices;
			desc.indices = indices;
			desc.activeEdgeAngle = std::acos(activeEdgeCosThreshold);
			return desc;
		}

		uint32_t TriangleCount() const { return (uint32_t)(indices.size() / 3); }

		bool HasTriangle(uint32_t t) const { return true; } // Just for uniformity with other non-convex shapes that may have holes.

		void GetTriangle(uint32_t t, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const
		{
			a = vertices[indices[3 * t]];
			b = vertices[indices[3 * t + 1]];
			c = vertices[indices[3 * t + 2]];
		}

		const Math::Vector3& TriangleNormal(uint32_t t) const { return normals[t]; }

		// The vertex indices of 't' triangle's corners.
		void TriangleVertices(uint32_t t, uint32_t& i0, uint32_t& i1, uint32_t& i2) const
		{
			i0 = indices[3 * t];
			i1 = indices[3 * t + 1];
			i2 = indices[3 * t + 2];
		}

		const Math::Vector3& Vertex(uint32_t index) const { return vertices[index]; }

		bool IsEdgeActive(uint32_t t, int edge) const { return (activeEdges[t] >> edge) & 1; }

		bool IsFeatureActive(uint32_t t, uint16_t feature) const
		{
			switch (feature & TriangleFeature::Mask)
			{
			case TriangleFeature::Face:    return true;
			case TriangleFeature::Edge0:   return IsEdgeActive(t, 0);
			case TriangleFeature::Edge1:   return IsEdgeActive(t, 1);
			case TriangleFeature::Edge2:   return IsEdgeActive(t, 2);
			case TriangleFeature::Vertex0: return IsEdgeActive(t, 0) || IsEdgeActive(t, 2);
			case TriangleFeature::Vertex1: return IsEdgeActive(t, 0) || IsEdgeActive(t, 1);
			case TriangleFeature::Vertex2: return IsEdgeActive(t, 1) || IsEdgeActive(t, 2);
			default:                       return true;
			}
		}

		// The world bounds: the local bounds turned by the pose, as a box.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			const Math::Vector3 center = worldPose.LocalToWorld(localBounds.Center());
			const Math::Vector3 half = 0.5f * (localBounds.max - localBounds.min);

			const Math::Vector3 ax = worldPose.rotation.Rotate(Math::Vector3(half.x, 0.0f, 0.0f));
			const Math::Vector3 ay = worldPose.rotation.Rotate(Math::Vector3(0.0f, half.y, 0.0f));
			const Math::Vector3 az = worldPose.rotation.Rotate(Math::Vector3(0.0f, 0.0f, half.z));

			const Math::Vector3 r(
				std::abs(ax.x) + std::abs(ay.x) + std::abs(az.x),
				std::abs(ax.y) + std::abs(ay.y) + std::abs(az.y),
				std::abs(ax.z) + std::abs(ay.z) + std::abs(az.z));

			return Math::Bounds::FromMinMax(center - r, center + r);
		}

		// Calls f(triangle) for every triangle whose bounds overlap the given local-space bounds. f may return false to stop.
		template <typename F>
		void QueryTriangles(const Math::Bounds& localQuery, F&& f) const
		{
			tree.Query(localQuery, [&](int t) { return f((uint32_t)t); });
		}

		// The nearest front face the ray hits.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using Math::Vector3;

			// In the mesh's space: its triangles are used as stored. Only turned and moved, so distances stay the same.
			const Vector3 origin = worldPose.WorldToLocal(r.origin);
			const Vector3 direction = worldPose.DirectionWorldToLocal(r.direction);

			bool found = false;

			tree.Raycast(origin, direction, r.distance, [&](int leaf, float& maxT)
				{
					const uint32_t t = (uint32_t)leaf;

					Vector3 a, b, c;
					GetTriangle(t, a, b, c);

					float distance, u, v;
					if (!Math::RaycastTriangleFront(origin, direction, a, b, c, maxT, distance, u, v))
						return;

					// Nearer hits only from here on.
					maxT = distance;
					found = true;

					outHit.distance = distance;
					outHit.worldPosition = r.origin + distance * r.direction;
					outHit.worldNormal = worldPose.DirectionLocalToWorld(normals[t]);
					outHit.index = (int)t;
					outHit.barycentric = Vector3(1.0f - u - v, u, v); // Weights of the corners at the hit point
				});

			return found;
		}

		// Sweeps a local box along a local unit direction for maxT, calling f(triangle, maxT) for every triangle whose bounds it
		// touches, roughly nearest first. f may lower maxT (float&) to skip farther triangles.
		template <typename F>
		void SweepTriangles(const Math::Bounds& localBox, const Math::Vector3& direction, float maxT, F&& f) const
		{
			tree.SweepBox(localBox, direction, maxT, [&](int leaf, float& t) { f((uint32_t)leaf, t); });
		}

	private:
		// Keeps the non-degenerate triangles, with their normals.
		void BuildTriangles(const std::vector<uint32_t>& source)
		{
			using Math::Vector3;

			const size_t count = source.size() / 3;
			indices.reserve(3 * count);
			normals.reserve(count);

			for (size_t t = 0; t < count; t++)
			{
				const Vector3& a = vertices[source[3 * t]];
				const Vector3& b = vertices[source[3 * t + 1]];
				const Vector3& c = vertices[source[3 * t + 2]];

				const Vector3 cross = Vector3::Cross(b - a, c - a);
				const float length = cross.Length();
				if (length < 1e-12f)
					continue;   // Degenerate: no face to collide with

				indices.push_back(source[3 * t]);
				indices.push_back(source[3 * t + 1]);
				indices.push_back(source[3 * t + 2]);
				normals.push_back(cross / length);
			}

			localBounds = Math::Bounds::FromMinMax(vertices.empty() ? Vector3::Zero() : vertices[0], vertices.empty() ? Vector3::Zero() : vertices[0]);
			for (const uint32_t i : indices)
				localBounds.Encapsulate(vertices[i]);
		}

		// An edge is active when a body can be pushed along its own normal by it: open edges, and convex edges that bend more
		// than the threshold. Edges between flat or concave neighbours are inactive: they push along the face normal instead.
		void FindActiveEdges()
		{
			using Math::Vector3;

			struct EdgeUse
			{
				uint32_t triangle[2];
				uint8_t edge[2];
				uint32_t count = 0;
			};

			const uint32_t triangleCount = TriangleCount();
			activeEdges.assign(triangleCount, 0b111);

			std::unordered_map<uint64_t, EdgeUse> edges;
			edges.reserve(3 * triangleCount);

			for (uint32_t t = 0; t < triangleCount; t++)
			{
				for (uint8_t e = 0; e < 3; e++)
				{
					const uint32_t i0 = indices[3 * t + e];
					const uint32_t i1 = indices[3 * t + (e + 1) % 3];
					const uint64_t key = i0 < i1 ? ((uint64_t)i0 << 32) | i1 : ((uint64_t)i1 << 32) | i0;

					EdgeUse& use = edges[key];
					if (use.count < 2)
					{
						use.triangle[use.count] = t;
						use.edge[use.count] = e;
					}
					use.count++;
				}
			}

			for (const auto& [key, use] : edges)
			{
				// Open edges and edges shared by more than two triangles stay active.
				if (use.count != 2)
					continue;

				const uint32_t t0 = use.triangle[0];
				const uint32_t t1 = use.triangle[1];
				const Vector3& n0 = normals[t0];
				const Vector3& n1 = normals[t1];
				const float cosAngle = Vector3::Dot(n0, n1);

				// Back to back (a thin wall seen from both sides): both faces can be hit, keep it active.
				if (cosAngle < -0.999848f)
					continue;

				// Convex when the other triangle's far corner lies below this triangle's plane.
				const Vector3& edgeStart = vertices[indices[3 * t0 + use.edge[0]]];
				const Vector3& farCorner = vertices[indices[3 * t1 + (use.edge[1] + 2) % 3]];
				const bool convex = Vector3::Dot(n0, farCorner - edgeStart) < 0.0f;

				if (convex && cosAngle < activeEdgeCosThreshold)
					continue;

				activeEdges[t0] &= (uint8_t)~(1u << use.edge[0]);
				activeEdges[t1] &= (uint8_t)~(1u << use.edge[1]);
			}
		}

		void BuildTree()
		{
			tree.Build((int)TriangleCount(), [this](int t)
				{
					Math::Vector3 a, b, c;
					GetTriangle((uint32_t)t, a, b, c);

					Math::Bounds bounds = Math::Bounds::FromMinMax(a, a);
					bounds.Encapsulate(b);
					bounds.Encapsulate(c);
					return Simd::Bounds4::FromBounds(bounds);
				});
		}
	};
}