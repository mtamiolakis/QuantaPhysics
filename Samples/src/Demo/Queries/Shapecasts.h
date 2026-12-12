#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <vector>

namespace QuantaRenderer::Demos
{
	// Sphere, capsule and box casts from all around a turning rigid box or a floating soft ball, drawn with their hits.
	class Shapecasts : public PhysicsDemo
	{
	public:
		Shapecasts();

		void Update() override;
		void SubmitDemo(RenderList& list) override;
		void DrawDescription() override;
		void DrawDemoDebug() override;
		void DrawDemoGUI() override;

	private:
		enum class BodyType { Rigid, Soft };

		// One shapecast and what it hit, for drawing.
		struct CastShape
		{
			Quanta::Math::Ray ray;
			bool hit = false;
			Quanta::ShapecastResult result = {};
		};

		BodyType bodyType = BodyType::Rigid;

		int shapeCastType = 0;   // An index into kShapecastTypeNames: sphere, capsule, box

		// Rigid: a kinematic box turning in place.
		bool hasBox = false;
		Quanta::RigidbodyHandle box = -1;   // handles have no default constructor

		// Soft: a ball floating in place (no gravity in this demo), loaded once from Ball.msh.
		bool hasBall = false;
		Quanta::SoftbodyHandle ball = -1;
		Quanta::ShapeHandle ballShape;
		Quanta::ColliderHandle ballCollider = {};
		int ballCollisionType = 0;   // An index into kCollisionTypeNames: particles, surface particles, surface triangles
		Quanta::SoftbodyDescription ballDescription = {};
		Quanta::SoftbodyBuildOutput ballBuild;           // The surface triangles (shapeIndices) and surface particles
		bool ballLoaded = false;

		// The casts go round the body when sweeping, so they cross its faces, edges and corners.
		bool sweep = true;
		float sweepSpeed = 0.3f;    // radians per second
		float sweepAngle = 0.0f;

		// How far above or below the body's center the casts aim, to hit off-center and miss.
		float aimOffset = 0.0f;

		// Cast while drawing, so the casts always match the body as it's drawn this frame.
		mutable std::vector<CastShape> casts;
		mutable int hitCount = 0;

		void SetBodyType(BodyType type);
		void SpawnBox();
		void SpawnBall();
		void SetBallCollisionType(int type);
		bool LoadBall();

		void DoShapecasts();
	};
}
