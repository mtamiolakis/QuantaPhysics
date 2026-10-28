#pragma once

#include <Demo/PhysicsDemo.h>
#include <Demo/Common/DemoUtilities.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A washing-machine drum full of ragdolls: a hollow cylinder of box colliders on one dynamic body,
	// hinged to the world about its horizontal axis and spun by the hinge's velocity motor.
	// Lifters on the inside wall carry the ragdolls up until they tumble back down.
	// A benchmark: ragdolls are fed in a few at a time until the chosen count is reached, and the step time is shown.
	class RagdollTumbler : public PhysicsDemo
	{
	public:
		RagdollTumbler();

		void Step(const float dt) override;
		void Submit(RenderList& list) override;
		void DrawHelpGUI() override;
		void DrawGUI() override;

	private:
		// A collider and the colour it's drawn with.
		struct DrumPart
		{
			Quanta::ColliderHandle collider;
			Color color;
		};

		Quanta::ColliderHandle floor;

		Quanta::RigidbodyHandle drum = -1;
		Quanta::JointHandle drumHinge = -1;
		std::vector<DrumPart> drumParts;          // drawn; the front cap isn't, so the inside stays visible

		std::vector<Utilities::Ragdoll> ragdolls;
		int targetCount = 70;                     // the slider: how many the Spawn button fills the drum up to
		int spawnTarget = 0;                      // what's being filled up to now (0: not spawning)
		float spawnTimer = 0.0f;                  // seconds of simulation until the next try

		// The physics step time (ms), smoothed so it's readable.
		float stepMilliseconds = 0.0f;

		bool motorOn = true;
		float drumSpeed = 1.2f;                   // rad/s
		float motorMaxTorque = 100000.0f;          // N m

		void SpawnDrum();

		// Writes the motor settings to the drum's hinge.
		void ApplyMotor();

		// Adds up to 'count' ragdolls, lying in free spots in the upper half of the drum, so they fall onto the ones already there.
		// Returns how many it added: fewer when the spots are taken, or the total would pass the maximum.
		int SpawnRagdolls(int count);

		// Removes every ragdoll, and stops any spawning in progress.
		void RemoveRagdolls();
	};
}
