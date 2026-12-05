#pragma once

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Log.h>
#include <Quanta/Math/Geometry.h>

#include <limits>

namespace Quanta::Utilities
{
	// A vertex embedded in a tetrahedron (volume constraint).
	struct TetEmbeddedVertex
	{
		int a, b, c, d;			// Particle indices
		float wa, wb, wc, wd;	// Weights for barycentric coords.
	};


	// Embeds a visual mesh, inside a tetrahedral simulation (one with TetrahedronVolumeConstraints).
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

			// Can't bind without tets.
			if (desc.tetrahedronVolumeConstraints.size() == 0)
			{
				QT_LOG_ERROR("Mesh embedding: the softbody has no tetrahedron volume constraints to bind the mesh to");
				return false;
			}

			bindings.reserve(vertexCount);

			bool bindingSuccessful = true;

			// For each vertex find the tetrahedron it belongs to.
			for (int i = 0; i < vertexCount; i++)
			{
				const Vector3& v = vertices[i];
				bool bound = false;

				// Find the tetrahedron this vertex belongs to.
				for (int tet = 0; tet < desc.tetrahedronVolumeConstraints.size(); tet++)
				{
					const TetrahedronVolumeConstraintDescription& volDesc = desc.tetrahedronVolumeConstraints[tet];

					// Particles
					const ParticleDescription& pA = desc.particles[volDesc.particleAIndex];
					const ParticleDescription& pB = desc.particles[volDesc.particleBIndex];
					const ParticleDescription& pC = desc.particles[volDesc.particleCIndex];
					const ParticleDescription& pD = desc.particles[volDesc.particleDIndex];

					// Is vertex inside tet?
					if (PointInTetrahedron(v, pA.position, pB.position, pC.position, pD.position))
					{
						TetEmbeddedVertex binding;

						binding.a = volDesc.particleAIndex;
						binding.b = volDesc.particleBIndex;
						binding.c = volDesc.particleCIndex;
						binding.d = volDesc.particleDIndex;

						// Get barycentric coords and bind
						if (TetrahedronBarycentric(v, pA.position, pB.position, pC.position, pD.position, binding.wa, binding.wb, binding.wc, binding.wd))
						{
							bindings.push_back(binding);

							bound = true;
							break;
						}
					}
				}

				if (!bound)
				{
					float closestTetDistanceSqr = std::numeric_limits<float>::max();
					int closestTetIndex = -1;

					// If we reach here it means that the vertex is not
					// inside a tetrahedron. Bind it to the closest tet instead.
					for (int tet = 0; tet < desc.tetrahedronVolumeConstraints.size(); tet++)
					{
						const TetrahedronVolumeConstraintDescription& volDesc = desc.tetrahedronVolumeConstraints[tet];

						// Particles
						const ParticleDescription& pA = desc.particles[volDesc.particleAIndex];
						const ParticleDescription& pB = desc.particles[volDesc.particleBIndex];
						const ParticleDescription& pC = desc.particles[volDesc.particleCIndex];
						const ParticleDescription& pD = desc.particles[volDesc.particleDIndex];

						// Compute distance to tet.
						const float distance = PointTetrahedronDistanceSq(v, pA.position, pB.position, pC.position, pD.position);

						if (distance < closestTetDistanceSqr)
						{
							closestTetDistanceSqr = distance;
							closestTetIndex = tet;
						}
					}

					// Bind it to the found tet.
					{
						const TetrahedronVolumeConstraintDescription& volDesc = desc.tetrahedronVolumeConstraints[closestTetIndex];

						// Particles
						const ParticleDescription& pA = desc.particles[volDesc.particleAIndex];
						const ParticleDescription& pB = desc.particles[volDesc.particleBIndex];
						const ParticleDescription& pC = desc.particles[volDesc.particleCIndex];
						const ParticleDescription& pD = desc.particles[volDesc.particleDIndex];

						TetEmbeddedVertex binding;

						binding.a = volDesc.particleAIndex;
						binding.b = volDesc.particleBIndex;
						binding.c = volDesc.particleCIndex;
						binding.d = volDesc.particleDIndex;

						//Get barycentric coords
						if (TetrahedronBarycentric(v, pA.position, pB.position, pC.position, pD.position, binding.wa, binding.wb, binding.wc, binding.wd))
						{
							bindings.push_back(binding);
						}
						else
						{
							binding.wa = 1.0f;
							binding.wb = .0f;
							binding.wc = .0f;
							binding.wd = .0f;

							bindings.push_back(binding);

							bindingSuccessful = false;
						}
					}
				}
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