#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <Quanta/Utilities/TetrahedralMeshEmbedding.h>

#include <random>
#include <vector>

namespace QuantaRenderer::Demos
{
	// A bowl of four static, inclined boxes (an upside-down pyramid without its tip) on the floor,
	// filled with softbodies (pentapuses, tori and balls), each drawn with a surface mesh embedded in its tetrahedra.
	// Softbodies are fed in from above a few at a time until the chosen count is reached.
	class SoftbodyBowl : public PhysicsDemo
	{
	public:
		SoftbodyBowl();
		~SoftbodyBowl();

		void PreStep(float dt) override;
		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoGUI() override;

	private:
		static constexpr int kTypeCount = 3;

		// A softbody type, loaded once: the description every spawn of it is added from,
		// and the embedding of its surface mesh (one per mesh in the model), which is the same for every spawn.
		struct SoftbodyType
		{
			bool valid = false;
			Quanta::SoftbodyDescription desc;
			Quanta::SoftbodyBuildOutput build;   // The surface triangles (shapeIndices) and surface particles
			std::vector<Quanta::Utilities::TetrahedralMeshEmbedding> embeddings;
		};

		// A spawned softbody and its own copy of the surface mesh, deformed every frame.
		struct Instance
		{
			Quanta::SoftbodyHandle body;
			Quanta::ShapeHandle shape;
			int type;
			Model model;
		};

		Quanta::ColliderHandle floor;
		std::vector<Quanta::ColliderHandle> bowlWalls;

		SoftbodyType types[kTypeCount];
		std::vector<Instance> instances;

		// Spawn settings, applied to the next spawns.
		int selectedType = 1;                     // an index into the types, or kTypeCount: random
		int collisionType = 2;                    // an index into kCollisionTypeNames: surface triangles
		float contactRadius = 0.005f;

		int targetCount = 50;                     // the slider: how many the Spawn button fills the bowl up to
		int spawnTarget = 50;                     // what's being filled up to now (0: not spawning)
		float spawnTimer = 0.0f;                  // seconds of simulation until the next try

		std::mt19937 random{ 12345 };             // seeded: the same choices every run

		bool showRenderMesh = true;

		void SpawnBowl();

		// Imports a type's tetrahedral mesh and binds its surface mesh to it.
		void LoadType(int typeIndex);

		// Adds up to 'count' softbodies, in the free spots above the bowl. Returns how many it added.
		int SpawnSoftbodies(int count);

		// Adds one softbody of the type, centered at 'center', turned at random.
		void SpawnSoftbody(int typeIndex, const Quanta::Math::Vector3& center);

		// Removes every softbody, and stops any spawning in progress.
		void RemoveSoftbodies();
	};
}
