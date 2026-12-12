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
		int a, b, c;            // Particle indices
		float wa, wb, wc;       // Barycentric weights of the closest point on the triangle
		float height;           // Distance along the interpolated normal at that point
	};

	/**
	 * @brief Moves a render mesh with a cloth, so a detailed mesh can follow a coarse simulated one.
	 *
	 * Each vertex is tied to the closest point on the simulated triangles, and keeps its height above them.
	 * @ingroup Softbodies
	 */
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
		/**
		 * @brief Ties the mesh's vertices to the triangles, at the description's particle positions. Call it once, before adding the body.
		 * @param desc The softbody's description.
		 * @param simTriangles 3 particle indices per triangle, like SoftbodyBuildOutput::shapeIndices from ClothBuilder.
		 * @param vertices The mesh's vertices, in the same space as the description's particles.
		 * @param vertexCount The number of vertices.
		 * @return `true` if the mesh was tied, `false` if there are no triangles.
		 */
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
						closest = { (int)a, (int)b, (int)c, bar.x, bar.y, bar.z, 0.0f };
						closestPoint = q;
					}
				}

				closest.height = Vector3::Dot(v - closestPoint, InterpolatedNormal(closest));
				bindings.push_back(closest);
			}

			return true;
		}

		/**
		 * @brief Moves the mesh's vertices to follow the softbody. Call it after each step.
		 * @param[out] vertices Gets the vertices, in world space. Must hold as many as were bound.
		 * @param softbody The softbody the description was added as.
		 */
		void Deform(Math::Vector3* vertices, const SoftbodyRef softbody)
		{
			auto particlesPos = softbody.GetParticlePositions();
			ComputeParticleNormals(softbody.GetParticleCount(), [&](uint32_t i) -> const Math::Vector3& { return particlesPos[i]; });

			for (size_t i = 0; i < bindings.size(); i++)
			{
				const TriangleEmbeddedVertex& binding = bindings[i];

				const Math::Vector3 onSurface = binding.wa * particlesPos[binding.a] + binding.wb * particlesPos[binding.b] + binding.wc * particlesPos[binding.c];
				vertices[i] = onSurface + binding.height * InterpolatedNormal(binding);
			}
		}
	};
}