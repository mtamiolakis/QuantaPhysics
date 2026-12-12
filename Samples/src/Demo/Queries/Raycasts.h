#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A body in the center with rays cast at it from all around, to check the raycast queries.
	// The body is either a rotating kinematic box or a floating softbody ball.
	class Raycasts : public PhysicsDemo
	{
	public:
		Raycasts();

		void Update() override;
		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoDebug() override;
		void DrawDemoGUI() override;

	private:
		enum class BodyType { Rigid, Soft };

		// One ray and what it hit, for drawing.
		struct CastRay
		{
			Quanta::Math::Ray ray;
			bool hit = false;
			Quanta::RaycastResult result = {};
		};

		BodyType bodyType = BodyType::Rigid;

		// Rigid: a kinematic box turning in place.
		bool hasBox = false;
		Quanta::RigidbodyHandle box = -1;   // handles have no default constructor

		// Soft: a ball floating in place (no gravity in this demo), loaded once from Ball.msh.
		bool hasBall = false;
		Quanta::SoftbodyHandle ball = -1;
		Quanta::ShapeHandle ballShape;
		Quanta::ColliderHandle ballCollider = {};
		int ballCollisionType = 0; // 0=Particles, 1=SurfaceParticles, 2=Surface Triangles
		Quanta::SoftbodyDescription ballDescription = {};
		Quanta::SoftbodyBuildOutput ballBuild;           // The surface triangles (shapeIndices) and surface particles
		bool ballLoaded = false;

		// Rays go round the body when sweeping, so they cross its faces, edges and corners.
		bool sweep = true;
		float sweepSpeed = 0.3f;    // radians per second
		float sweepAngle = 0.0f;

		// How far above or below the body's center the rays aim, to hit off-center and miss.
		float aimOffset = 0.0f;

		// Cast while drawing, so the rays always match the body as it's drawn this frame.
		mutable std::vector<CastRay> rays;
		mutable int hitCount = 0;

		void SetBodyType(BodyType type);
		void SpawnBox();
		void SpawnBall();
		void SetBallCollisionType(int type);
		bool LoadBall();

		void CastRays();
	};
}
