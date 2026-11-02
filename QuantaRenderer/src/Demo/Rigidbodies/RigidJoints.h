#pragma once

#include <Demo/PhysicsDemo.h>
#include <Quanta.h>

#include <string>
#include <vector>

namespace QuantaRenderer::Demos
{
	// Rigid joints: a row of exhibitions, one per joint type, each joining a dynamic body to a static kinematic holder.
	// On the sides, a rope bridge with a box dropped on it, and a pile of ragdolls.
	// Hold G over a body to drag it with the mouse (a distance joint to a kinematic cursor).
	class RigidJoints : public PhysicsDemo
	{
	public:
		RigidJoints();

		void Update() override;
		void Step(const float dt) override;
		void Submit(RenderList& list) override;
		void DrawDebug() override;
		void DrawHelpGUI() override;
		void DrawGUI() override;

	private:
		// A body and the colour it's drawn with.
		struct Body
		{
			Quanta::RigidbodyHandle handle;
			Color color;
		};

		enum class JointKind { Distance, Fixed, Ball, Hinge, Slider };

		// A joint to draw: the anchor on each side, relative to the body's origin (world space for a world side).
		struct JointVisual
		{
			Quanta::RigidbodyHandle bodyA;
			Quanta::Math::Vector3 anchorA;
			Quanta::RigidbodyHandle bodyB;    // -1: the world
			Quanta::Math::Vector3 anchorB;
			JointKind kind;
			Quanta::Math::Quaternion frameA = Quanta::Math::Quaternion::Identity();   // hinge, slider: its x axis is the joint's axis, on body A
		};

		struct Label
		{
			Quanta::Math::Vector3 position;
			std::string text;
		};

		Quanta::ColliderHandle floor;
		std::vector<Body> bodies;
		std::vector<JointVisual> jointVisuals;
		std::vector<Label> labels;

		int droppedBoxes = 0;
		int droppedRagdolls = 0;

		// Dragging: a kinematic body without colliders follows the mouse, and a distance joint pulls the grabbed body to it.
		Quanta::RigidbodyHandle cursor = -1;
		Quanta::Math::Vector3 cursorTarget = {};
		bool dragging = false;
		Quanta::JointHandle dragJoint = -1;
		Quanta::RigidbodyHandle dragBody = -1;
		Quanta::Math::Vector3 dragAnchor = {};    // the grabbed point, relative to the body's origin
		float dragDistance = 0.0f;                // from the camera, kept while dragging
		float dragCompliance = 0.01f;             // 0: rigid; higher: a softer, springy pull

		bool showJoints = true;

		// ---- Scene building ----

		// A body with one collider of 'shape', its inertia from the shape and mass.
		template <typename TShape>
		Quanta::RigidbodyHandle SpawnBody(const TShape& shape, const Quanta::Math::Pose& pose, float mass, bool kinematic, Color color);

		// The joints between bodies as they are now: each body's anchor is the same world point (or frame), so nothing jumps.
		void AddDistance(Quanta::RigidbodyHandle a, const Quanta::Math::Vector3& worldA, Quanta::RigidbodyHandle b, const Quanta::Math::Vector3& worldB, float minDistance, float maxDistance);
		void AddFixed(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const Quanta::Math::Vector3& worldPoint);
		void AddBall(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const Quanta::Math::Pose& worldFrame, float swingY, float swingZ, float twist);
		void AddHinge(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const Quanta::Math::Pose& worldFrame, float minAngle, float maxAngle);
		void AddSlider(Quanta::RigidbodyHandle a, Quanta::RigidbodyHandle b, const Quanta::Math::Pose& worldFrame, float minDistance, float maxDistance);

		// An anchor frame relative to the body's origin, from a world frame (the world frame itself for the world).
		Quanta::Math::Pose AnchorOf(Quanta::RigidbodyHandle body, const Quanta::Math::Pose& worldFrame);

		void SpawnDistanceExhibit(const Quanta::Math::Vector3& center);
		void SpawnFixedExhibit(const Quanta::Math::Vector3& center);
		void SpawnBallExhibit(const Quanta::Math::Vector3& center);
		void SpawnHingeExhibit(const Quanta::Math::Vector3& center);
		void SpawnSliderExhibit(const Quanta::Math::Vector3& center);

		void SpawnBridge();
		void DropBox();

		void SpawnRagdollPile();

		// A ragdoll built standing at 'root' (its feet at the origin, facing +z), so 'root' can lay it down.
		void SpawnRagdoll(const Quanta::Math::Pose& root, Color color);

		// One more ragdoll, lying, dropped onto the pile.
		void DropRagdoll(int index, float height);

		// Dragging.
		void BeginDrag();
		void EndDrag();
		Quanta::Math::Vector3 MouseTarget() const;
	};
}
