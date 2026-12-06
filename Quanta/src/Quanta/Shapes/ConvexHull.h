#pragma once

#include <Quanta/Shapes/ConvexHullDescription.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/ShapeCategory.h>
#include <Quanta/Shapes/RayShapeHit.h>

#include <vector>
#include <cstdint>
#include <cfloat>
#include <cmath>
#include <algorithm>

namespace Quanta
{
	// A convex polyhedron around its centre of mass. Edges are half-edges in twin pairs: edge e's twin is e ^ 1.
	struct ConvexHull
	{
		static constexpr ShapeType Type = ShapeType::ConvexHull;
		static constexpr ShapeCategory Category = ShapeCategory::Convex;

		static constexpr uint16_t kNoFace = 0xFFFF;

		struct HalfEdge
		{
			uint16_t next;      // The next half-edge counter-clockwise around its face
			uint16_t face;      // The face it belongs to
			uint8_t origin;     // The vertex it starts at
		};

		struct Plane
		{
			Math::Vector3 normal;   // Unit, outwards
			float offset;           // dot(normal, p) == offset on the face
		};

		std::vector<Math::Vector3> vertices;    // Local space, around the centre of mass
		std::vector<HalfEdge> edges;
		std::vector<uint16_t> vertexEdges;      // Per vertex: a half-edge starting there
		std::vector<uint16_t> faceEdges;        // Per face: its first half-edge
		std::vector<Plane> planes;              // Per face
		Math::Bounds localBounds = Math::Bounds::Zero();
		Math::Matrix3x3 unitInertia = Math::Matrix3x3::Diagonal(Math::Vector3::Zero());   // For a mass of 1, about the centre of mass
		float volume = 0.0f;
		float maxRadius = 0.0f;     // The farthest vertex from the origin
		float innerRadius = 0.0f;   // The nearest face plane to the origin

		ConvexHull() = default;

		ConvexHull(const ConvexHullDescription& desc)
			: vertices(desc.vertices)
		{
			if (vertices.empty())
				return;

			BuildEdges(desc);
			BuildPlanes();
			ComputeMassProperties();

			localBounds = Math::Bounds::FromMinMax(vertices[0], vertices[0]);
			for (const Math::Vector3& v : vertices)
				localBounds.Encapsulate(v);

			for (const Math::Vector3& v : vertices)
				maxRadius = std::max(maxRadius, v.Length());

			innerRadius = maxRadius;
			for (const Plane& plane : planes)
				innerRadius = std::min(innerRadius, std::max(plane.offset, 0.0f));
		}

		ConvexHullDescription ToDescription() const
		{
			ConvexHullDescription desc;
			desc.vertices = vertices;

			for (const uint16_t first : faceEdges)
			{
				uint8_t count = 0;
				uint16_t e = first;
				do
				{
					desc.faceIndices.push_back(edges[e].origin);
					count++;
					e = edges[e].next;
				} while (e != first);

				desc.faceVertexCounts.push_back(count);
			}

			return desc;
		}

		int FaceCount() const { return (int)faceEdges.size(); }

		static int Twin(int edge) { return edge ^ 1; }

		const Math::Vector3& EdgeStart(int edge) const { return vertices[edges[edge].origin]; }
		const Math::Vector3& EdgeEnd(int edge) const { return vertices[edges[edge ^ 1].origin]; }

		// The vertex furthest along a local direction.
		// TODO: SIMD over a padded SoA copy of the vertices if we detect spikes in the profiler.
		int Support(const Math::Vector3& direction) const
		{
			int best = 0;
			float bestDot = Math::Vector3::Dot(vertices[0], direction);

			for (int i = 1; i < (int)vertices.size(); i++)
			{
				const float d = Math::Vector3::Dot(vertices[i], direction);
				if (d > bestDot)
				{
					bestDot = d;
					best = i;
				}
			}

			return best;
		}

		// The exact world bounds: world axis k seen from the hull is row k of its rotation, and the extremes along it give the box.
		Math::Bounds ComputeBounds(const Math::Pose& worldPose) const
		{
			using Math::Vector3;

			const Math::Matrix3x3 r = Math::Matrix3x3::RotationMatrix(worldPose.rotation);
			const Vector3 axes[3] =
			{
				Vector3(r.col[0].x, r.col[1].x, r.col[2].x),
				Vector3(r.col[0].y, r.col[1].y, r.col[2].y),
				Vector3(r.col[0].z, r.col[1].z, r.col[2].z),
			};

			Vector3 lo, hi;
			for (int k = 0; k < 3; k++)
			{
				float minDot = FLT_MAX;
				float maxDot = -FLT_MAX;

				for (const Vector3& v : vertices)
				{
					const float d = Vector3::Dot(axes[k], v);
					minDot = std::min(minDot, d);
					maxDot = std::max(maxDot, d);
				}

				lo[k] = minDot;
				hi[k] = maxDot;
			}

			return Math::Bounds::FromMinMax(worldPose.position + lo, worldPose.position + hi);
		}

		void ExpandBoundsForRotation(Math::Bounds& bounds, float turn) const
		{
			ExpandBounds(bounds, AngularBoundsExpansion(turn, maxRadius, maxRadius - innerRadius));
		}

		Math::Matrix3x3 ComputeUnitInertiaTensor() const
		{
			return unitInertia;
		}

		float ComputeVolume() const
		{
			return volume;
		}

		// Clips the ray against every face plane, in the hull's space. A ray that starts inside is ignored.
		bool Raycast(const Math::Ray& r, const Math::Pose& worldPose, RayShapeHit& outHit) const
		{
			using Math::Vector3;

			const Vector3 origin = worldPose.WorldToLocal(r.origin);
			const Vector3 direction = worldPose.DirectionWorldToLocal(r.direction);

			float tEnter = 0.0f;
			float tExit = r.distance;
			int enterFace = -1;

			for (int f = 0; f < (int)planes.size(); f++)
			{
				const Plane& plane = planes[f];
				const float denominator = Vector3::Dot(plane.normal, direction);
				const float gap = plane.offset - Vector3::Dot(plane.normal, origin);   // Positive on the inner side

				// Parallel to this face: no hit unless the origin is on its inner side.
				if (std::abs(denominator) < 1e-12f)
				{
					if (gap < 0.0f)
						return false;

					continue;
				}

				const float t = gap / denominator;

				if (denominator < 0.0f)
				{
					// Going in through this plane.
					if (t > tEnter)
					{
						tEnter = t;
						enterFace = f;
					}
				}
				else
				{
					// Coming out through it.
					tExit = std::min(tExit, t);
				}

				if (tEnter > tExit)
					return false;
			}

			if (enterFace < 0)
				return false;

			outHit.distance = tEnter;
			outHit.worldPosition = r.origin + tEnter * r.direction;
			outHit.worldNormal = worldPose.DirectionLocalToWorld(planes[enterFace].normal);
			return true;
		}

		// A face's area, with its centroid (local space) through 'outCentroid'.
		float ComputeFaceArea(size_t face, Math::Vector3& outCentroid) const
		{
			// Fan from the face's first corner.
			const uint16_t first = faceEdges[face];
			const Math::Vector3& a = vertices[edges[first].origin];

			float area = 0.0f;
			Math::Vector3 centroid = Math::Vector3::Zero();
			for (uint16_t e = edges[first].next; edges[e].next != first; e = edges[e].next)
			{
				const Math::Vector3& b = vertices[edges[e].origin];
				const Math::Vector3& c = vertices[edges[edges[e].next].origin];
				const float triangleArea = 0.5f * Math::Vector3::Cross(b - a, c - a).Length();

				area += triangleArea;
				centroid += (triangleArea / 3.0f) * (a + b + c);
			}

			outCentroid = area > 0.0f ? centroid * (1.0f / area) : a;
			return area;
		}

	private:
		// The first face to use an edge makes both half-edges; the face on the other side finds its own as the twin.
		void BuildEdges(const ConvexHullDescription& desc)
		{
			const int vertexCount = (int)vertices.size();
			const int faceCount = (int)desc.faceVertexCounts.size();

			// The half-edge from vertex a to b, at a * vertexCount + b. -1 until made.
			std::vector<int> lookup(vertexCount * vertexCount, -1);
			std::vector<uint16_t> loop;

			vertexEdges.assign(vertexCount, 0);
			faceEdges.resize(faceCount);

			int start = 0;
			for (int f = 0; f < faceCount; f++)
			{
				const int count = desc.faceVertexCounts[f];
				loop.clear();

				for (int i = 0; i < count; i++)
				{
					const int from = desc.faceIndices[start + i];
					const int to = desc.faceIndices[start + (i + 1) % count];

					int e = lookup[to * vertexCount + from];
					if (e >= 0)
					{
						e ^= 1;
					}
					else
					{
						e = (int)edges.size();
						edges.push_back({ 0, kNoFace, (uint8_t)from });
						edges.push_back({ 0, kNoFace, (uint8_t)to });
					}

					lookup[from * vertexCount + to] = e;

					edges[e].face = (uint16_t)f;
					vertexEdges[from] = (uint16_t)e;
					loop.push_back((uint16_t)e);
				}

				for (int i = 0; i < count; i++)
					edges[loop[i]].next = loop[(i + 1) % count];

				faceEdges[f] = loop[0];
				start += count;
			}
		}

		// Newell's normal, which stays right for faces that are only nearly flat. The offset goes through the face's centroid.
		void BuildPlanes()
		{
			using Math::Vector3;

			planes.resize(faceEdges.size());

			for (int f = 0; f < FaceCount(); f++)
			{
				Vector3 normal = Vector3::Zero();
				Vector3 centroid = Vector3::Zero();
				int count = 0;

				const uint16_t first = faceEdges[f];
				uint16_t e = first;
				do
				{
					const Vector3& a = EdgeStart(e);
					const Vector3& b = EdgeStart(edges[e].next);

					normal += Vector3((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y));
					centroid += a;
					count++;

					e = edges[e].next;
				} while (e != first);

				normal = normal / normal.Length();
				planes[f] = { normal, Vector3::Dot(normal, centroid / (float)count) };
			}
		}

		// Volume and inertia from tetrahedra between the origin (the centre of mass) and each face's triangle fan.
		// A tetrahedron (0, a, b, c) has covariance det/120 * (aa^T + bb^T + cc^T + ss^T), with s = a + b + c.
		void ComputeMassProperties()
		{
			using Math::Vector3;
			using Math::Matrix3x3;

			float volume6 = 0.0f;
			Matrix3x3 covariance = Matrix3x3::Diagonal(Vector3::Zero());

			for (const uint16_t first : faceEdges)
			{
				const Vector3& a = EdgeStart(first);

				for (uint16_t e = edges[first].next; edges[e].next != first; e = edges[e].next)
				{
					const Vector3& b = EdgeStart(e);
					const Vector3& c = EdgeStart(edges[e].next);
					const Vector3 s = a + b + c;

					const float det = Vector3::Dot(a, Vector3::Cross(b, c));
					volume6 += det;

					covariance = covariance + (det / 120.0f) * (Matrix3x3::OuterProduct(a, a) + Matrix3x3::OuterProduct(b, b)
						+ Matrix3x3::OuterProduct(c, c) + Matrix3x3::OuterProduct(s, s));
				}
			}

			volume = volume6 / 6.0f;

			if (volume <= 0.0f)
				return;

			const float trace = covariance.col[0].x + covariance.col[1].y + covariance.col[2].z;
			unitInertia = (1.0f / volume) * (trace * Matrix3x3::Identity() - covariance);
		}
	};
}