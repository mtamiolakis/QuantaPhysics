#pragma once

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Log.h>
#include <Quanta/Math/Geometry.h>

#include <array>
#include <limits>
#include <vector>

namespace Quanta::Utilities
{
	// A vertex embedded in a tetrahedron.
	struct TetEmbeddedVertex
	{
		int a, b, c, d;			// Particle indices
		float wa, wb, wc, wd;	// Weights for barycentric coords.
	};


	/**
	 * @brief Moves a render mesh with a volumetric softbody, so a detailed mesh can follow a coarse tetrahedral one.
	 *
	 * Each vertex is tied to the tetrahedron that holds it, or the closest one. The body needs tetrahedron volume or elasticity constraints.
	 * @ingroup Softbodies
	 */
	class TetrahedralMeshEmbedding
	{
	private:
		std::vector<TetEmbeddedVertex> bindings = {};

	public:
		/** @brief Creates an embedding with no mesh bound. */
		TetrahedralMeshEmbedding()
		{
		}
		
		/**
		 * @brief Ties the mesh's vertices to the tetrahedra, at the description's particle positions. Call it once, before adding the body.
		 * @param desc The softbody's description.
		 * @param vertices The mesh's vertices, in the same space as the description's particles.
		 * @param vertexCount The number of vertices.
		 * @return `true` if every vertex was tied, `false` if the body has no tetrahedra or a vertex couldn't be tied. Untied vertices follow one corner of their tetrahedron.
		 */
		bool Bind(const SoftbodyDescription& desc, const Math::Vector3* vertices, const int vertexCount)
		{
			using namespace Quanta::Math;

			// Note:	If we ever decide that particle indices will change at runtime (for optimization or other reasons)
			//			this will break. We must then use the handles of the particles to compute their actual index.

			bindings.clear();

			// The tetrahedra: the volume constraints', or the elasticity constraints' when there are none.
			std::vector<std::array<int, 4>> tets;
			tets.reserve(desc.tetrahedronVolumeConstraints.size());
			for (const TetrahedronVolumeConstraintDescription& c : desc.tetrahedronVolumeConstraints)
				tets.push_back({ c.particleAIndex, c.particleBIndex, c.particleCIndex, c.particleDIndex });

			if (tets.empty())
			{
				tets.reserve(desc.tetrahedronElasticityConstraints.size());
				for (const TetrahedronElasticityConstraintDescription& c : desc.tetrahedronElasticityConstraints)
					tets.push_back({ c.particleAIndex, c.particleBIndex, c.particleCIndex, c.particleDIndex });
			}

			// Can't bind without tets.
			if (tets.empty())
			{
				QT_LOG_ERROR("Mesh embedding: the softbody has no tetrahedron volume or elasticity constraints to bind the mesh to");
				return false;
			}

			bindings.reserve(vertexCount);

			bool bindingSuccessful = true;

			for (int i = 0; i < vertexCount; i++)
			{
				const Vector3& v = vertices[i];

				// The tetrahedron containing the vertex, or else the closest one.
				int boundTet = -1;
				float closestDistanceSqr = std::numeric_limits<float>::max();
				for (int t = 0; t < (int)tets.size(); t++)
				{
					const std::array<int, 4>& tet = tets[t];
					const Vector3& a = desc.particles[tet[0]].position;
					const Vector3& b = desc.particles[tet[1]].position;
					const Vector3& c = desc.particles[tet[2]].position;
					const Vector3& d = desc.particles[tet[3]].position;

					if (PointInTetrahedron(v, a, b, c, d))
					{
						boundTet = t;
						break;
					}

					const float distanceSqr = PointTetrahedronDistanceSq(v, a, b, c, d);
					if (distanceSqr < closestDistanceSqr)
					{
						closestDistanceSqr = distanceSqr;
						boundTet = t;
					}
				}

				const std::array<int, 4>& tet = tets[boundTet];
				TetEmbeddedVertex binding;
				binding.a = tet[0];
				binding.b = tet[1];
				binding.c = tet[2];
				binding.d = tet[3];

				if (!TetrahedronBarycentric(v, desc.particles[tet[0]].position, desc.particles[tet[1]].position,
					desc.particles[tet[2]].position, desc.particles[tet[3]].position, binding.wa, binding.wb, binding.wc, binding.wd))
				{
					binding.wa = 1.0f;
					binding.wb = binding.wc = binding.wd = 0.0f;
					bindingSuccessful = false;
				}

				bindings.push_back(binding);
			}

			return bindingSuccessful;
		}

		/**
		 * @brief Moves the mesh's vertices to follow the softbody. Call it after each step.
		 * @param[out] vertices Gets the vertices, in world space. Must hold as many as were bound.
		 * @param softbody The softbody the description was added as.
		 */
		void Deform(Math::Vector3* vertices, const SoftbodyRef softbody) const
		{
			auto particlesPos = softbody.GetParticlePositions();
			for (int i = 0; i < bindings.size(); i++)
			{
				const TetEmbeddedVertex& binding = bindings[i];

				const Quanta::Math::Vector3& a = particlesPos[binding.a];
				const Quanta::Math::Vector3& b = particlesPos[binding.b];
				const Quanta::Math::Vector3& c = particlesPos[binding.c];
				const Quanta::Math::Vector3& d = particlesPos[binding.d];

				// v = wa * a + wb * b + wc * c + wd * d
				vertices[i] = binding.wa * a + binding.wb * b + binding.wc * c + binding.wd * d;
			}
		}
	};
}