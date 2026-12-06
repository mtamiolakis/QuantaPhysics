#pragma once

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Log.h>
#include <Quanta/Math/Geometry.h>

#include <limits>
#include <vector>

namespace Quanta::Utilities
{
	// A vertex embedded on a triangle of the simulation surface.
	struct TriangleEmbeddedVertex
	{
		uint32_t a, b, c;       // Particle indices
		float wa, wb, wc;       // Barycentric weights of the closest point on the triangle
		float height;           // Distance along the interpolated normal at that point
	};

	// Embeds a visual mesh on the triangles of a surface simulation (cloth), e.g. a high resolution mesh on a low resolution cloth.
	class TriangleMeshEmbedding
	{
	private:
		std::vector<TriangleEmbeddedVertex> bindings;
		std::vector<uint32_t> triangles;            // 3 particle indices each
		std::vector<Math::Vector3> particleNormals; // Scratch: per particle, area weighted

		// Area weighted normals at the particles the triangles use.
		template <typename PositionOf>
		void ComputeParticleNormals(size_t particleCount, PositionOf&& positionOf)
		{
			using Math::Vector3;

			particleNormals.assign(particleCount, Vector3::Zero());

			for (size_t t = 0; t + 2 < triangles.size(); t += 3)
			{
				const uint32_t i0 = triangles[t], i1 = triangles[t + 1], i2 = triangles[t + 2];
				const Vector3& p0 = positionOf(i0);

				// Unnormalized: its length is twice the area, which weights the sum.
				const Vector3 n = Vector3::Cross(positionOf(i1) - p0, positionOf(i2) - p0);
				particleNormals[i0] += n;
				particleNormals[i1] += n;
				particleNormals[i2] += n;
			}
		}

		Math::Vector3 InterpolatedNormal(const TriangleEmbeddedVertex& binding) const
		{
			const Math::Vector3 n = binding.wa * particleNormals[binding.a] + binding.wb * particleNormals[binding.b] + binding.wc * particleNormals[binding.c];
			const float length = n.Length();
			return length > 1e-12f ? n / length : Math::Vector3::Zero();
		}

	public:
		// Called once to bind the mesh to the triangles, at the description's particle positions.
		// 'simTriangles' are in particle indices, e.g. a ClothBuilder output's shapeIndices.
		bool Bind(const SoftbodyDescription& desc, const std::vector<uint32_t>& simTriangles, const Math::Vector3* vertices, const int vertexCount)
		{
			using namespace Quanta::Math;

			bindings.clear();
			triangles = simTriangles;

			if (triangles.size() < 3)
			{
				QT_LOG_ERROR("Triangle mesh embedding: no triangles to bind the mesh to");
				return false;
			}

			ComputeParticleNormals(desc.particles.size(), [&](uint32_t i) -> const Vector3& { return desc.particles[i].position; });

			bindings.reserve(vertexCount);

			// TODO: Query the closest triangles through a BVH if binding large meshes is slow.
			for (int i = 0; i < vertexCount; i++)
			{
				const Vector3& v = vertices[i];

				float closestDistanceSqr = std::numeric_limits<float>::max();
				TriangleEmbeddedVertex closest = {};
				Vector3 closestPoint;

				for (size_t t = 0; t + 2 < triangles.size(); t += 3)
				{
					const uint32_t a = triangles[t], b = triangles[t + 1], c = triangles[t + 2];

					Vector3 bar;
					const Vector3 q = ClosestPointOnTriangle(v, desc.particles[a].position, desc.particles[b].position, desc.particles[c].position, bar);

					const float distanceSqr = (v - q).LengthSqr();
					if (distanceSqr < closestDistanceSqr)
					{
						closestDistanceSqr = distanceSqr;
						closest = { a, b, c, bar.x, bar.y, bar.z, 0.0f };
						closestPoint = q;
					}
				}

				closest.height = Vector3::Dot(v - closestPoint, InterpolatedNormal(closest));
				bindings.push_back(closest);
			}

			return true;
		}

		// Called to update the mesh vertices from the simulation.
		void Deform(Math::Vector3* vertices, const SoftbodyHandle handle, const SoftbodyCollection& softbodies)
		{
			const Softbody& body = softbodies.GetInternalSoftbody(handle);

			ComputeParticleNormals(body.particles.size(), [&](uint32_t i) -> const Math::Vector3& { return body.particles[i].pos; });

			for (size_t i = 0; i < bindings.size(); i++)
			{
				const TriangleEmbeddedVertex& binding = bindings[i];

				const Math::Vector3 onSurface = binding.wa * body.particles[binding.a].pos + binding.wb * body.particles[binding.b].pos + binding.wc * body.particles[binding.c].pos;
				vertices[i] = onSurface + binding.height * InterpolatedNormal(binding);
			}
		}
	};
}