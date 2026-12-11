#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A probe shape (sphere, box or capsule) moving through a ring of static shapes and a floating softbody ball,
	// to check the overlap queries. Colliders the probe overlaps turn red; the ball's overlapped particles are marked.
	class Overlaps : public PhysicsDemo
	{
	public:
		Overlaps();

		void Update() override;
		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoDebug() override;
		void DrawDemoGUI() override;

	private:
		enum class ProbeType { Sphere, Box, Capsule };

		// The ball's collider: spheres on its particles (all, or the surface ones), or its surface triangles.
		enum class BallCollider { AllParticles, SurfaceParticles, SurfaceTriangles };

		// The static shapes in the scene, drawn red while the probe overlaps them.
		struct SceneCollider
		{
			Quanta::ColliderHandle handle;
			bool isTrigger = false;
			Color defaultColor; // Color when not overlapping.
		};

		std::vector<SceneCollider> sceneColliders;

		// The ball: floats in place (no gravity in this demo), loaded once from Ball.msh.
		bool ballLoaded = false;
		Quanta::SoftbodyHandle ball = -1;   // handles have no default constructor
		Quanta::ColliderHandle ballCollider = {};
		Quanta::ShapeHandle ballShape = {};
		BallCollider ballColliderType = BallCollider::SurfaceParticles;
		float ballParticleRadius = 0.0f;                 // The particle colliders': half the average surface edge
		Quanta::SoftbodyDescription ballDescription = {};
		Quanta::SoftbodyBuildOutput ballBuild;           // The surface triangles (shapeIndices) and surface particles (sorted)

		// The probe.
		ProbeType probeType = ProbeType::Sphere;
		float probeRadius = 0.6f;                                    // sphere and capsule
		float probeHeight = 1.2f;                                    // capsule: length of the straight part
		Quanta::Math::Vector3 probeHalfExtents = { 0.5f, 0.3f, 0.7f }; // box
		Quanta::Math::Vector3 probeEuler = { 20.0f, 30.0f, 0.0f };     // degrees
		bool spinProbe = true;
		float spinSpeed = 40.0f;                                     // degrees per second, around y

		// Motion: along a path through the scene, or placed by hand.
		bool followPath = true;
		float pathSpeed = 0.5f;
		float pathTime = 0.0f;
		Quanta::Math::Vector3 probePosition = { 0.0f, 1.5f, 0.0f };

		// Query options.
		bool hitTriggers = true;

		bool queryParticles = true;
		bool useColliderRadius = true;            // Query the particles with the collider's radius: then it agrees with the world query
		float particleRadius = 0.0f;
		bool surfaceOnly = false;

		// Results of this frame's queries, made in Submit so they match what's drawn.
		std::vector<Quanta::ColliderHandle> hits;
		std::vector<uint32_t> overlappedParticles;
		float queryMicroseconds = 0.0f;           // smoothed, both queries together

		Quanta::Math::Pose ProbePose() const;
		void RunQueries();
		bool IsHit(Quanta::ColliderHandle handle) const;

		void SpawnScene();
		void SpawnFloor();
		bool LoadBall();
		void SetBallCollider(BallCollider type);
		float ColliderRadius();
		float QueryParticleRadius();

		void DrawProbe(Color color) const;
	};
}
