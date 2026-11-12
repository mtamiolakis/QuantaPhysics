#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <Quanta/Utilities/TetrahedralMeshEmbedding.h>

#include <random>
#include <vector>

namespace QuantaRenderer::Demos
{
	// The ragdoll tumbler's washing-machine drum, filled with softbodies (jellies, tori and balls) instead of ragdolls:
	// a hollow cylinder of box colliders on one dynamic body, hinged to the world about its horizontal axis and spun by the
	// hinge's velocity motor. Lifters on the inside wall carry the softbodies up until they tumble back down.
	// A benchmark: the softbodies keep moving, so every run averages over many configurations instead of one settled pile.
	class SoftbodyTumbler : public PhysicsDemo
	{
	public:
		SoftbodyTumbler();
		~SoftbodyTumbler();

		void Step(const float dt) override;
		void Submit(RenderList& list) override;
		void DrawHelpGUI() override;
		void DrawDebug() override;
		void DrawGUI() override;

	private:
		static constexpr int kTypeCount = 3;

		// A collider and the colour it's drawn with.
		struct DrumPart
		{
			Quanta::ColliderHandle collider;
			Color color;
		};

		// A softbody type, loaded once: the description every spawn of it is added from,
		// and the embedding of its surface mesh (one per mesh in the model), which is the same for every spawn.
		struct SoftbodyType
		{
			bool valid = false;
			Quanta::SoftbodyDescription desc;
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

		Quanta::RigidbodyHandle drum = -1;
		Quanta::JointHandle drumHinge = -1;
		std::vector<DrumPart> drumParts;          // drawn; the front cap isn't, so the inside stays visible

		SoftbodyType types[kTypeCount];
		std::vector<Instance> instances;

		// Spawn settings, applied to the next spawns.
		int selectedType = kTypeCount;            // an index into the types, or kTypeCount: random
		int collisionType = 2;                    // Surface Triangles
		bool autoContactRadius = true;
		float contactRadius = 0.03f;

		int targetCount = 30;                     // the slider: how many the Spawn button fills the drum up to
		int spawnTarget = 0;                      // what's being filled up to now (0: not spawning)
		float spawnTimer = 0.0f;                  // seconds of simulation until the next try

		std::mt19937 random{ 12345 };             // seeded: the same choices every run

		// The physics step time (ms), smoothed so it's readable.
		float stepMilliseconds = 0.0f;

		bool motorOn = true;
		float drumSpeed = 1.0f;                   // rad/s
		float motorMaxTorque = 100000.0f;         // N m

		bool showRenderMesh = true;
		bool showSimulationMesh = false;

		void SpawnDrum();

		// Writes the motor settings to the drum's hinge.
		void ApplyMotor();

		// Imports a type's tetrahedral mesh and binds its surface mesh to it.
		void LoadType(int typeIndex);

		// Adds up to 'count' softbodies, in free spots in the upper half of the drum. Returns how many it added.
		int SpawnSoftbodies(int count);

		// Adds one softbody of the type, centred at 'center', turned at random.
		void SpawnSoftbody(int typeIndex, const Quanta::Math::Vector3& center);

		// Removes every softbody, and stops any spawning in progress.
		void RemoveSoftbodies();
	};
}
