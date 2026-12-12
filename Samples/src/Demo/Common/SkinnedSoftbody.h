#pragma once

#include <Demo/Common/DemoUtilities.h>
#include <Rendering/MeshUtilities.h>
#include <Rendering/RenderList.h>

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

	// A rope simulated as a chain of particles and drawn as a tube around its curve.
	struct SkinnedRope
	{
		Quanta::SoftbodyHandle body;
		Quanta::ColliderHandle collider;
		Model model = {};
		std::vector<Quanta::Utilities::SegmentMeshEmbedding> embeddings;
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
		std::vector<Quanta::Math::Vector3> pinDirections;   // World space: the particles furthest along each are pinned, e.g. up for a curtain
		ClothCollider collider = ClothCollider::Triangles;
		float contactRadius = 0.02f;           // m - Particle radius, capsule radius or surface thickness
		bool selfCollision = false;
		float distanceCompliance = 0.0f;       // Stretch: 0 is inextensible
		float bendCompliance = 250.0f;         // Bend: higher is softer
	};

	struct SkinnedSoftbodyOptions
	{
		Quanta::VolumetricBuildOptions build;     // Which constraints to build. Its mass is replaced by SpawnSkinnedSoftbody's
		float contactRadius = 0.03f;              // m - Surface thickness
		float distanceCompliance = 0.005f;        // Edges
		float volumeCompliance = 0.0f;            // Volumes: 0 is incompressible
		float youngModulus = 50000.0f;            // Pa - Elasticity stiffness
		float poissonRatio = 0.45f;               // Elasticity volume preservation, below 0.5
	};

	struct SkinnedRopeOptions
	{
		float segmentLength = 0.0f;                         // m - > 0 resamples, 0 keeps the points
		bool closed = false;
		Quanta::Collections::Span<uint32_t> pinnedPoints;   // Input point indices
		float radius = 0.03f;                               // m - Tube and contact radius
		int sides = 12;
		int ringsPerSegment = 4;
		bool selfCollision = false;
		float distanceCompliance = 0.0f;
		float bendCompliance = 0.01f;
	};

	inline bool SpawnSkinnedSoftbody(Quanta::PhysicsWorld& world, const char* tetMeshPath, const char* surfaceMeshPath, float scale, float mass,
		const Quanta::Math::Pose& pose, Color color, SkinnedSoftbody& out, const SkinnedSoftbodyOptions& options = {})
	{
		using namespace Quanta;

		VolumetricBuildOptions buildOptions = options.build;
		buildOptions.mass = mass;

		SoftbodyDescription desc;
		SoftbodyBuildOutput build;
		if (!ImportSoftbody(tetMeshPath, scale, buildOptions, desc, &build))
			return false;

		for (SoftPhysicsMaterialDescription& material : desc.physicsMaterials)
		{
			material.distanceConstraintCompliance = options.distanceCompliance;
			material.tetrahedronVolumeConstraintCompliance = options.volumeCompliance;
			material.tetrahedronElasticityYoungModulus = options.youngModulus;
			material.tetrahedronElasticityPoissonRatio = options.poissonRatio;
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

		out.body = world.AddSoftbody(desc, pose);
		world.AddCollider(ColliderDescription(out.body, world.AddSoftbodyTrianglesShape(SoftbodyTrianglesShapeDescription(out.body, build.shapeIndices, options.contactRadius))));
		return true;
	}

	// Builds a cloth from the simulation mesh, binds the render mesh to its triangles and spawns it with the chosen collision shape.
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

		if (!options.pinDirections.empty())
		{
			// The directions are in world space, the description in body space.
			std::vector<uint32_t> pinned;
			for (const Math::Vector3& direction : options.pinDirections)
				ParticleSelection::Furthest(desc, pose.DirectionWorldToLocal(direction), 1e-3f, pinned);
			desc.PinParticles(pinned);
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

		out.body = world.AddSoftbody(desc, pose);
		out.collider = ColliderHandle();

		ShapeHandle shape;
		switch (options.collider)
		{
		case ClothCollider::None:
			return true;

		case ClothCollider::Particles:
			shape = world.AddSoftbodyParticlesShape(SoftbodyParticlesShapeDescription(out.body, options.contactRadius, options.selfCollision));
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
			shape = world.AddSoftbodySegmentsShape(SoftbodySegmentsShapeDescription(out.body, segments, options.contactRadius, options.selfCollision));
			break;
		}

		case ClothCollider::Triangles:
			shape = world.AddSoftbodyTrianglesShape(SoftbodyTrianglesShapeDescription(out.body, triangles, options.contactRadius, options.selfCollision, true));
			break;
		}

		out.collider = world.AddCollider(ColliderDescription(out.body, shape));
		return true;
	}

	// Moves the surface mesh to the body's particles and adds it to the render list.
	template <typename TSkinned>
	inline void SubmitSkinned(TSkinned& skinned, Quanta::PhysicsWorld& world, RenderList& list, bool doubleSided = false)
	{
		for (int m = 0; m < skinned.model.meshCount; m++)
		{
			Mesh& mesh = skinned.model.meshes[m];

			skinned.embeddings[m].Deform(reinterpret_cast<Quanta::Math::Vector3*>(mesh.vertices), world.GetSoftbodyRef(skinned.body));
			SmoothShade(mesh);

			UpdateMeshBuffer(mesh, 0, mesh.vertices, mesh.vertexCount * 3 * sizeof(float), 0);   // positions
			UpdateMeshBuffer(mesh, 2, mesh.normals, mesh.vertexCount * 3 * sizeof(float), 0);    // normals

			list.meshes.push_back({ &mesh, MatrixIdentity(), skinned.color, doubleSided });
		}
	}

	// 'points' in body space, along the rope.
	inline bool SpawnSkinnedRope(Quanta::PhysicsWorld& world, Quanta::Collections::Span<Quanta::Math::Vector3> points, float mass,
		const Quanta::Math::Pose& pose, Color color, SkinnedRope& out, const SkinnedRopeOptions& options = {})
	{
		using namespace Quanta;

		SoftbodyDescription desc;
		SoftbodyBuildOutput build;
		RopeOptions ropeOptions;
		ropeOptions.mass = mass;
		ropeOptions.segmentLength = options.segmentLength;
		ropeOptions.closed = options.closed;
		if (RopeBuilder::Build(points, ropeOptions, desc, &build) != RopeResult::Success)
			return false;

		if (options.pinnedPoints.Size() > 0)
		{
			std::vector<uint32_t> pinned;
			for (uint32_t point : options.pinnedPoints)
			{
				if (point < build.particleOfVertex.size() && build.particleOfVertex[point] != SoftbodyBuildOutput::kNoParticle)
					pinned.push_back(build.particleOfVertex[point]);
			}
			desc.PinParticles(pinned);
		}

		desc.physicsMaterials[0].distanceConstraintCompliance = options.distanceCompliance;
		desc.physicsMaterials[0].segmentBendConstraintCompliance = options.bendCompliance;

		const std::vector<uint32_t>& segments = build.shapeIndices;
		std::vector<Math::Vector3> centerline;
		centerline.reserve(segments.size() / 2 + 1);
		for (size_t s = 0; s < segments.size(); s += 2)
			centerline.push_back(desc.particles[segments[s]].position);
		if (!options.closed)
			centerline.push_back(desc.particles[segments.back()].position);

		Mesh tube = GenMeshTube(centerline.data(), (int)centerline.size(), options.closed, options.radius, options.sides, options.ringsPerSegment);
		if (tube.vertexCount == 0)
			return false;

		out.color = color;
		out.model = LoadModelFromMesh(tube);
		out.embeddings.resize(1);
		out.embeddings[0].Bind(desc, segments, reinterpret_cast<const Math::Vector3*>(out.model.meshes[0].vertices), out.model.meshes[0].vertexCount);

		out.body = world.AddSoftbody(desc, pose);
		out.collider = world.AddCollider(ColliderDescription(out.body, world.AddSoftbodySegmentsShape(SoftbodySegmentsShapeDescription(out.body, segments, options.radius, options.selfCollision))));
		return true;
	}
}
