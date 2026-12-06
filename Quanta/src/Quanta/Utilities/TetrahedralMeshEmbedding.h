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


	// Embeds a visual mesh inside a tetrahedral simulation (one with tetrahedron volume or elasticity constraints).
	class TetrahedralMeshEmbedding
	{
	private:
		std::vector<TetEmbeddedVertex> bindings = {};

	public:
		TetrahedralMeshEmbedding()
		{
		}
		
		// Called once to bind the given mesh at the tetrahedra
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

		// Called to update the mesh vertices from the simulation.
		void Deform(Math::Vector3* vertices, const SoftbodyHandle handle, const SoftbodyCollection& softbodies) const
		{
			const Softbody& body = softbodies.GetInternalSoftbody(handle);

			for (int i = 0; i < bindings.size(); i++)
			{
				const TetEmbeddedVertex& binding = bindings[i];

				const Particle& a = body.particles[binding.a];
				const Particle& b = body.particles[binding.b];
				const Particle& c = body.particles[binding.c];
				const Particle& d = body.particles[binding.d];

				// v = wa * a + wb * b + wc * c + wd * d
				vertices[i] = binding.wa * a.pos + binding.wb * b.pos + binding.wc * c.pos + binding.wd * d.pos;
			}
		}
	};
}