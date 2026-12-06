#pragma once

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>
#include <Rendering/RenderList.h>

#include <algorithm>
#include <limits>
#include <vector>

namespace QuantaRenderer::Demos::Utilities
{
	// A softbody simulated as a tetrahedral mesh (.msh) and drawn with a surface mesh (.glb) bound to its tetrahedra.
	struct SkinnedSoftbody
	{
		Quanta::SoftbodyHandle body;
		Model model = {};
		std::vector<Quanta::Utilities::TetrahedralMeshEmbedding> embeddings;
		Color color = WHITE;
	};

	// A cloth simulated as a low resolution mesh and drawn with a high resolution one bound to its triangles.
	struct SkinnedCloth
	{
		Quanta::SoftbodyHandle body;
		Quanta::ColliderHandle collider;   // Invalid with ClothCollider::None
		Model model = {};
		std::vector<Quanta::Utilities::TriangleMeshEmbedding> embeddings;
		Color color = WHITE;
	};

	// What the cloth collides with: its particles, its edges as capsules, or its triangles.
	enum class ClothCollider
	{
		None,
		Particles,
		Segments,
		Triangles
	};

	struct SkinnedClothOptions
	{
		Quanta::Math::Vector3 pinDirection = Quanta::Math::Vector3::Zero();   // World space: the particles furthest along it are pinned. Zero pins none
		ClothCollider collider = ClothCollider::Triangles;
		float contactRadius = 0.02f;           // m - Particle radius, capsule radius or surface thickness
		bool selfCollision = false;
		float distanceCompliance = 0.0f;       // Stretch: 0 is inextensible
		float bendCompliance = 250.0f;         // Bend: higher is softer
	};

	inline bool SpawnSkinnedSoftbody(Quanta::PhysicsWorld& world, const char* tetMeshPath, const char* surfaceMeshPath, float scale, float mass,
		const Quanta::Math::Pose& pose, Color color, SkinnedSoftbody& out)
	{
		using namespace Quanta;

		SoftbodyDescription desc;
		if (!ImportSoftbody(tetMeshPath, scale, mass, desc))
			return false;

		for (SoftPhysicsMaterialDescription& material : desc.physicsMaterials)
		{
			material.distanceConstraintCompliance = 0.005f;
			material.tetrahedronVolumeConstraintCompliance = 0.0f;
		}

		// The surface mesh is bound in the file's frame, scaled like the tetrahedra.
		out.color = color;
		out.model = LoadModel(surfaceMeshPath);
		out.embeddings.resize(out.model.meshCount);
		for (int m = 0; m < out.model.meshCount; m++)
		{
			Mesh& mesh = out.model.meshes[m];
			WeldMeshVertices(mesh);

			Math::Vector3* vertices = reinterpret_cast<Math::Vector3*>(mesh.vertices);
			for (int v = 0; v < mesh.vertexCount; v++)
				vertices[v] = scale * vertices[v];

			out.embeddings[m].Bind(desc, vertices, mesh.vertexCount);
		}

		out.body = world.Add(desc, pose);
		world.Add(ColliderDescription(out.body, world.Add(SoftbodyTrianglesShapeDescription(out.body, 0.03f))));
		return true;
	}

	// The particles furthest along 'pinDirection' (world space) are pinned, e.g. up for a curtain.
	inline bool SpawnSkinnedCloth(Quanta::PhysicsWorld& world, const char* simulationMeshPath, const char* renderMeshPath, float mass,
		const Quanta::Math::Pose& pose, Color color, SkinnedCloth& out, const SkinnedClothOptions& options = {})
	{
		using namespace Quanta;

		Model simulationModel = LoadModel(simulationMeshPath);
		if (simulationModel.meshCount == 0)
		{
			UnloadModel(simulationModel);
			return false;
		}

		Mesh& simulationMesh = simulationModel.meshes[0];
		WeldMeshVertices(simulationMesh);

		const Math::Vector3* vertices = reinterpret_cast<const Math::Vector3*>(simulationMesh.vertices);
		const std::vector<uint32_t> indices(simulationMesh.indices, simulationMesh.indices + simulationMesh.triangleCount * 3);

		SoftbodyDescription desc;
		SoftbodyBuildOutput build;
		ClothOptions clothOptions;
		clothOptions.mass = mass;
		const ClothResult result = ClothBuilder::Build({ vertices, simulationMesh.vertexCount }, indices, clothOptions, desc, &build);
		UnloadModel(simulationModel);

		if (result != ClothResult::Success)
			return false;

		const std::vector<uint32_t>& triangles = build.shapeIndices;

		if (options.pinDirection.LengthSqr() > 0.0f)
		{
			float furthest = -std::numeric_limits<float>::max();
			for (const auto& particle : desc.particles)
				furthest = std::max(furthest, Math::Vector3::Dot(pose.rotation.Rotate(particle.position), options.pinDirection));

			for (auto& particle : desc.particles)
				if (Math::Vector3::Dot(pose.rotation.Rotate(particle.position), options.pinDirection) >= furthest - 1e-3f)
					particle.inverseMass = 0.0f;
		}

		desc.physicsMaterials[0].distanceConstraintCompliance = options.distanceCompliance;
		desc.physicsMaterials[0].dihedralBendConstraintCompliance = options.bendCompliance;

		out.color = color;
		out.model = LoadModel(renderMeshPath);
		out.embeddings.resize(out.model.meshCount);
		for (int m = 0; m < out.model.meshCount; m++)
		{
			Mesh& mesh = out.model.meshes[m];
			WeldMeshVertices(mesh);
			out.embeddings[m].Bind(desc, triangles, reinterpret_cast<const Math::Vector3*>(mesh.vertices), mesh.vertexCount);
		}

		out.body = world.Add(desc, pose);
		out.collider = ColliderHandle();

		ShapeHandle shape;
		switch (options.collider)
		{
		case ClothCollider::None:
			return true;

		case ClothCollider::Particles:
			shape = world.Add(SoftbodyParticlesShapeDescription(out.body, options.contactRadius, options.selfCollision));
			break;

		case ClothCollider::Segments:
		{
			// The cloth's edges: one per distance constraint.
			std::vector<uint32_t> segments;
			segments.reserve(desc.distanceConstraints.size() * 2);
			for (const DistanceConstraintDescription& edge : desc.distanceConstraints)
			{
				segments.push_back((uint32_t)edge.particleAIndex);
				segments.push_back((uint32_t)edge.particleBIndex);
			}
			shape = world.Add(SoftbodySegmentsShapeDescription(out.body, segments, options.contactRadius, options.selfCollision));
			break;
		}

		case ClothCollider::Triangles:
			shape = world.Add(SoftbodyTrianglesShapeDescription(out.body, triangles, options.contactRadius, options.selfCollision, true));
			break;
		}

		out.collider = world.Add(ColliderDescription(out.body, shape));
		return true;
	}

	// Moves the surface mesh to the body's particles and adds it to the render list.
	template <typename TSkinned>
	inline void SubmitSkinned(TSkinned& skinned, const Quanta::PhysicsWorld& world, RenderList& list, bool doubleSided = false)
	{
		for (int m = 0; m < skinned.model.meshCount; m++)
		{
			Mesh& mesh = skinned.model.meshes[m];

			skinned.embeddings[m].Deform(reinterpret_cast<Quanta::Math::Vector3*>(mesh.vertices), skinned.body, world.softbodies);
			SmoothShade(mesh);

			UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
			UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

			list.meshes.push_back({ &mesh, MatrixIdentity(), skinned.color, doubleSided });
		}
	}
}
