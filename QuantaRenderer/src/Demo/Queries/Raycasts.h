#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// A body in the centre with rays cast at it from all around, to check the raycast queries.
	// The body is either a rotating kinematic box or a floating softbody ball.
	class Raycasts : public PhysicsDemo
	{
	public:
		Raycasts();

		void Update() override;
		void Submit(RenderList& list) override;
		void DrawDebug() override;
		void DrawGUI() override;

	private:
		enum class BodyType { Rigid, Soft };

		// One ray and what it hit, for drawing.
		struct CastRay
		{
			Quanta::Math::Ray ray;
			bool hit = false;
			Quanta::RaycastResult result = {};
		};

		Quanta::ColliderHandle floor;

		BodyType bodyType = BodyType::Rigid;

		// Rigid: a kinematic box turning in place.
		bool hasBox = false;
		Quanta::RigidbodyHandle box = -1;   // handles have no default constructor

		// Soft: a ball floating in place (no gravity in this demo), loaded once from Ball.msh.
		bool hasBall = false;
		Quanta::SoftbodyHandle ball = -1;
		Quanta::ColliderHandle ballCollider = {};
		Quanta::SoftbodyCollisionType ballCollisionType = Quanta::SoftbodyCollisionType::SurfaceTriangles;
		Quanta::SoftbodyDescription ballDescription = {};
		bool ballLoaded = false;

		// Rays go round the body when sweeping, so they cross its faces, edges and corners.
		bool sweep = true;
		float sweepSpeed = 0.3f;    // radians per second
		float sweepAngle = 0.0f;

		// How far above or below the body's centre the rays aim, to hit off-centre and miss.
		float aimOffset = 0.0f;

		// Cast while drawing, so the rays always match the body as it's drawn this frame.
		mutable std::vector<CastRay> rays;
		mutable int hitCount = 0;

		void SetBodyType(BodyType type);
		void SpawnBox();
		void SpawnBall();
		void SetBallCollisionType(Quanta::SoftbodyCollisionType type);
		bool LoadBall();

		void CastRays();
		void DrawBallWireframe() const;
	};
}
