#include "InspectorPanel.h"

#include <Quanta.h>
#include <Quanta/Shapes/Refs/SphereShapeRef.h>
#include <Quanta/Shapes/Refs/BoxShapeRef.h>
#include <Quanta/Shapes/Refs/CapsuleShapeRef.h>
#include <Quanta/Shapes/Refs/ConvexHullShapeRef.h>
#include <Quanta/Shapes/Refs/TriangleMeshShapeRef.h>
#include <Quanta/Shapes/Refs/HeightFieldShapeRef.h>
#include <Quanta/Shapes/Refs/SoftbodyParticlesShapeRef.h>
#include <Quanta/Shapes/Refs/SoftbodySegmentsShapeRef.h>
#include <Quanta/Shapes/Refs/SoftbodyTrianglesShapeRef.h>
#include <Application/ApplicationContext.h>

#include <imgui.h>

#include <algorithm>
#include <cstdarg>
#include <vector>

namespace QuantaRenderer::UI
{
	namespace
	{
		const char* kShapeTypeNames[] = { "Sphere", "Box", "Capsule", "ConvexHull", "TriangleMesh", "HeightField", "Softbody Particles", "Softbody Segments", "Softbody Triangles"};

		// Names in CombineMode's order.
		const char* const kCombineModeNames[] = { "Average", "Geometric mean", "Minimum", "Multiply", "Maximum" };

		// Names in CollisionDetectionMode's order.
		const char* const kCollisionDetectionModeNames[] = { "Discrete", "Speculative" };

		// Is the collider still in the world? A selected body may have been removed since it was clicked and reentered.
		// TODO: add const getter for collider ref
		bool ColliderExists(const Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle)
		{
			return world.colliders.ColliderExists(handle);
		}

		// TODO: Add public api for getting material refs.
		int CountMaterialUsers(const Quanta::PhysicsWorld& world, Quanta::SurfaceMaterialHandle material)
		{
			int count = 0;

			for (int i = 0; i < (int)world.colliders.colliders.size(); i++)
			{
				const Quanta::ColliderHandle handle(i);
				if (!world.colliders.ColliderExists(handle))
					continue;

				if ((int)world.colliders.colliders[i].surfaceMaterial == (int)material)
					count++;
			}

			return count;
		}

		// A readonly label and a value.
		void Row(const char* label, const char* format, ...)
		{
			ImGui::TextDisabled("%s", label);
			ImGui::SameLine(140.0f);

			va_list args;
			va_start(args, format);
			ImGui::TextV(format, args);
			va_end(args);
		}

		// How many colliders use the shape. Shared shapes are read-only: returns false for them.
		bool DrawShapeUsers(const Quanta::ShapeRefBase& shape)
		{
			const uint32_t users = shape.GetColliderCount();
			Row("Used by", "%u collider%s", users, users == 1 ? "" : "s");
			if (users <= 1)
				return true;

			ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.30f, 1.0f), "Shared: read-only. Give the collider its own shape to edit it.");
			return false;
		}

		// What every softbody shape shows: its body, particles and self collision, and an editable radius.
		void DrawSoftShapeCommon(const Quanta::SoftShapeRefBase& shape)
		{
			Row("Body", "%d", (int)shape.GetBody());
			Row("Particles", "%u", shape.GetParticleCount());
			Row("Self collision", "%s", shape.HasSelfCollision() ? "yes" : "no");

			float radius = shape.GetRadius();
			if (ImGui::DragFloat("Contact radius", &radius, 0.001f, 0.001f, 1.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic))
				shape.SetRadius(radius);
			ImGui::SetItemTooltip("How far from the particles contacts start: the particles' radius, the tube's or the skin's.");
		}

		// A combo box for a CombineMode. Returns true when the user picked a different one.
		bool CombineCombo(const char* label, Quanta::CombineMode& mode)
		{
			int index = (int)((uint8_t)mode);
			if (!ImGui::Combo(label, &index, kCombineModeNames, IM_ARRAYSIZE(kCombineModeNames)))
				return false;

			mode = (Quanta::CombineMode)index;
			return true;
		}

		// ------ Joints ------
		// Read and written through the joints' references. The solver reads these values every substep, so edits apply straight away.
		// Each widget returns true when the user changed the value, so only changes are written back.

		const char* const kSwingShapeNames[] = { "Cone", "Pyramid" };
		const char* const kMotorModeNames[] = { "Off", "Velocity", "Position" };

		constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;

		bool DrawCompliance(const char* label, float& compliance)
		{
			const bool changed = ImGui::DragFloat(label, &compliance, 0.00001f, 0.0f, 1.0f, "%.6f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("0: rigid. Larger: softer, springy.");
			return changed;
		}

		bool DrawDamping(const char* label, float& damping)
		{
			const bool changed = ImGui::DragFloat(label, &damping, 1.0f, 0.0f, 10000.0f, "%.1f /s", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("How fast relative motion across the joint dies out. 0: none.");
			return changed;
		}

		void DrawConnected(Quanta::RigidbodyHandle body)
		{
			if (body.IsValid())
				Row("Connected body", "%d", (int)body);
			else
				Row("Connected body", "World");
		}

		// A joint frame: its position and rotation (Euler angles), relative to its body's origin (world space for the world).
		bool DrawAnchor(const char* label, Quanta::Math::Pose& anchor)
		{
			ImGui::PushID(label);
			ImGui::TextDisabled("%s", label);

			float position[3] = { anchor.position.x, anchor.position.y, anchor.position.z };
			const bool moved = ImGui::DragFloat3("Position", position, 0.005f, 0.0f, 0.0f, "%.3f");

			const Quanta::Math::Vector3 euler = anchor.rotation.ToEuler();
			float angles[3] = { euler.x, euler.y, euler.z };
			const bool turned = ImGui::DragFloat3("Rotation", angles, 0.5f, 0.0f, 0.0f, "%.1f deg");

			if (moved)
				anchor.position = Quanta::Math::Vector3(position[0], position[1], position[2]);
			if (turned)
				anchor.rotation = Quanta::Math::Quaternion::Euler(angles[0], angles[1], angles[2]);

			ImGui::PopID();
			return moved || turned;
		}

		// Both frames of a rigid joint, edited through its reference. Moving a frame makes the joint pull the bodies to match.
		template <typename TJointRef>
		void DrawAnchors(const TJointRef& joint)
		{
			Quanta::Math::Pose anchor = joint.GetAnchor();
			if (DrawAnchor("Anchor (main body)", anchor))
				joint.SetAnchor(anchor);

			Quanta::Math::Pose connected = joint.GetConnectedAnchor();
			if (DrawAnchor(joint.GetConnectedBody().IsValid() ? "Anchor (connected body)" : "Anchor (world)", connected))
				joint.SetConnectedAnchor(connected);
		}

		// One side of a limit: on/off, the value (an angle, or a distance when 'angular' is false), its compliance and restitution.
		bool DrawLimit(const char* label, Quanta::JointLimit& limit, bool angular, float minValue, float maxValue)
		{
			ImGui::PushID(label);

			bool changed = ImGui::Checkbox("##enabled", &limit.enabled);
			ImGui::SameLine();

			ImGui::BeginDisabled(!limit.enabled);
			if (angular)
				changed |= ImGui::SliderAngle(label, &limit.limit, minValue, maxValue);
			else
				changed |= ImGui::DragFloat(label, &limit.limit, 0.01f, minValue, maxValue, "%.3f m");
			ImGui::Indent();
			changed |= DrawCompliance("Compliance", limit.compliance);
			changed |= ImGui::SliderFloat("Restitution", &limit.restitution, 0.0f, 1.0f, "%.2f");
			ImGui::Unindent();
			ImGui::EndDisabled();

			ImGui::PopID();
			return changed;
		}

		// A hinge's (angular) or a slider's (linear) motor.
		bool DrawMotor(Quanta::JointMotor& motor, bool angular)
		{
			ImGui::TextDisabled("Motor");

			bool changed = false;
			int mode = (int)motor.mode;
			if (ImGui::Combo("Mode", &mode, kMotorModeNames, IM_ARRAYSIZE(kMotorModeNames)))
			{
				motor.mode = (Quanta::JointMotor::Mode)mode;
				changed = true;
			}

			ImGui::BeginDisabled(motor.mode == Quanta::JointMotor::Mode::Off);
			if (motor.mode == Quanta::JointMotor::Mode::Position)
			{
				if (angular)
					changed |= ImGui::SliderAngle("Target angle", &motor.target, -180.0f, 180.0f);
				else
					changed |= ImGui::DragFloat("Target position", &motor.target, 0.01f, -100.0f, 100.0f, "%.3f m");
				changed |= ImGui::SliderFloat("Motor damping", &motor.damping, 0.0f, 100.0f, "%.1f");
			}
			else if (angular)
				changed |= ImGui::DragFloat("Target speed", &motor.target, 0.05f, -50.0f, 50.0f, "%.2f rad/s");
			else
				changed |= ImGui::DragFloat("Target speed", &motor.target, 0.01f, -50.0f, 50.0f, "%.2f m/s");

			if (angular)
				changed |= ImGui::DragFloat("Max torque", &motor.maxForce, 0.1f, 0.0f, 1000.0f, "%.1f N m", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			else
				changed |= ImGui::DragFloat("Max force", &motor.maxForce, 0.1f, 0.0f, 10000.0f, "%.1f N", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);

			if (motor.mode == Quanta::JointMotor::Mode::Position)
				changed |= DrawCompliance("Motor compliance", motor.compliance);
			ImGui::EndDisabled();

			return changed;
		}

		void DrawDistanceEnd(const char* label, const Quanta::DistanceJointEnd& end)
		{
			switch (end.kind)
			{
			case Quanta::DistanceJointEnd::Kind::Rigidbody: Row(label, "Body %d", (int)end.rigidbody); break;
			case Quanta::DistanceJointEnd::Kind::Particle:  Row(label, "Softbody %d, particle %d", (int)end.softbody, end.particle); break;
			default:                                        Row(label, "World (%.2f %.2f %.2f)", end.anchor.x, end.anchor.y, end.anchor.z); break;
			}
		}

		void DrawDistanceJoint(const Quanta::DistanceJointRef& joint)
		{
			Row("Type", "Distance");
			DrawDistanceEnd("End A", joint.GetEndA());
			DrawDistanceEnd("End B", joint.GetEndB());
			Row("Distance", "%.3f m", joint.GetDistance());
			Row("Range error", "%.4f m", joint.GetRangeError());
			Row("Holding at", joint.IsAtMinDistance() ? "min" : (joint.IsAtMaxDistance() ? "max" : "-"));

			// Only a rigidbody or world end has an anchor (relative to the body's origin, or in world space).
			const Quanta::DistanceJointEnd endA = joint.GetEndA();
			if (endA.kind == Quanta::DistanceJointEnd::Kind::Rigidbody)
			{
				float anchorA[3] = { endA.anchor.x, endA.anchor.y, endA.anchor.z };
				if (ImGui::DragFloat3("Anchor A", anchorA, 0.005f, 0.0f, 0.0f, "%.3f"))
					joint.SetAnchorA(Quanta::Math::Vector3(anchorA[0], anchorA[1], anchorA[2]));
			}

			const Quanta::DistanceJointEnd endB = joint.GetEndB();
			if (endB.kind != Quanta::DistanceJointEnd::Kind::Particle)
			{
				float anchorB[3] = { endB.anchor.x, endB.anchor.y, endB.anchor.z };
				if (ImGui::DragFloat3("Anchor B", anchorB, 0.005f, 0.0f, 0.0f, "%.3f"))
					joint.SetAnchorB(Quanta::Math::Vector3(anchorB[0], anchorB[1], anchorB[2]));
			}

			// The reference keeps min <= max.
			float range[2] = { joint.GetMinDistance(), joint.GetMaxDistance() };
			if (ImGui::DragFloat2("Min / max", range, 0.01f, 0.0f, 100.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
				joint.SetRange(range[0], std::max(range[0], range[1]));
			ImGui::SetItemTooltip("Equal: a rod (or a spring, with compliance). Min below max: a rope, slack in between.");

			float compliance = joint.GetCompliance();
			if (DrawCompliance("Compliance", compliance))
				joint.SetCompliance(compliance);

			float damping = joint.GetDamping();
			if (DrawDamping("Damping", damping))
				joint.SetDamping(damping);
		}

		void DrawFixedJoint(const Quanta::FixedJointRef& joint)
		{
			Row("Type", "Fixed");
			DrawConnected(joint.GetConnectedBody());
			Row("Separation", "%.4f m", joint.GetSeparation());
			Row("Rotation error", "%.2f deg", joint.GetRotationError() * kRadToDeg);
			DrawAnchors(joint);

			float compliance = joint.GetCompliance();
			if (DrawCompliance("Compliance", compliance))
				joint.SetCompliance(compliance);

			float linearDamping = joint.GetLinearDamping();
			if (DrawDamping("Linear damping", linearDamping))
				joint.SetLinearDamping(linearDamping);

			float angularDamping = joint.GetAngularDamping();
			if (DrawDamping("Angular damping", angularDamping))
				joint.SetAngularDamping(angularDamping);
		}

		void DrawBallJoint(const Quanta::BallJointRef& joint)
		{
			using Quanta::JointLimit;

			Row("Type", "Ball");
			DrawConnected(joint.GetConnectedBody());
			Row("Swing / twist", "%.1f / %.1f deg", joint.GetSwingAngle() * kRadToDeg, joint.GetTwistAngle() * kRadToDeg);
			const bool atSwing = joint.IsAtSwingLimit();
			const bool atTwist = joint.IsAtTwistLimit();
			Row("At limit", "%s", atSwing && atTwist ? "swing, twist" : (atSwing ? "swing" : (atTwist ? "twist" : "-")));
			Row("Separation", "%.4f m", joint.GetSeparation());
			DrawAnchors(joint);

			float compliance = joint.GetCompliance();
			if (DrawCompliance("Compliance", compliance))
				joint.SetCompliance(compliance);

			float linearDamping = joint.GetLinearDamping();
			if (DrawDamping("Linear damping", linearDamping))
				joint.SetLinearDamping(linearDamping);

			int shape = (int)joint.GetSwingShape();
			if (ImGui::Combo("Swing shape", &shape, kSwingShapeNames, IM_ARRAYSIZE(kSwingShapeNames)))
				joint.SetSwingShape((Quanta::BallJointDescription::SwingShape)shape);

			ImGui::TextDisabled("Swing (tilting the joint's x axis)");
			JointLimit limit = joint.GetSwingYMin();
			if (DrawLimit("Around y, min", limit, true, -180.0f, 0.0f)) joint.SetSwingYMin(limit);
			limit = joint.GetSwingYMax();
			if (DrawLimit("Around y, max", limit, true, 0.0f, 180.0f)) joint.SetSwingYMax(limit);
			limit = joint.GetSwingZMin();
			if (DrawLimit("Around z, min", limit, true, -180.0f, 0.0f)) joint.SetSwingZMin(limit);
			limit = joint.GetSwingZMax();
			if (DrawLimit("Around z, max", limit, true, 0.0f, 180.0f)) joint.SetSwingZMax(limit);

			ImGui::TextDisabled("Twist (about the joint's x axis)");
			limit = joint.GetTwistMin();
			if (DrawLimit("Twist min", limit, true, -180.0f, 0.0f)) joint.SetTwistMin(limit);
			limit = joint.GetTwistMax();
			if (DrawLimit("Twist max", limit, true, 0.0f, 180.0f)) joint.SetTwistMax(limit);
		}

		void DrawHingeJoint(const Quanta::HingeJointRef& joint)
		{
			using Quanta::JointLimit;

			Row("Type", "Hinge");
			DrawConnected(joint.GetConnectedBody());
			Row("Angle", "%.1f deg", joint.GetAngle() * kRadToDeg);
			Row("Angular velocity", "%.2f rad/s", joint.GetAngularVelocity());
			Row("At limit", joint.IsAtMinLimit() ? "min" : (joint.IsAtMaxLimit() ? "max" : "-"));
			Row("Separation", "%.4f m", joint.GetSeparation());
			Row("Axis misalignment", "%.2f deg", joint.GetAxisMisalignment() * kRadToDeg);
			DrawAnchors(joint);

			float compliance = joint.GetCompliance();
			if (DrawCompliance("Compliance", compliance))
				joint.SetCompliance(compliance);

			float linearDamping = joint.GetLinearDamping();
			if (DrawDamping("Linear damping", linearDamping))
				joint.SetLinearDamping(linearDamping);

			float angularDamping = joint.GetAngularDamping();
			if (DrawDamping("Angular damping", angularDamping))
				joint.SetAngularDamping(angularDamping);

			ImGui::TextDisabled("Limits (the angle about the hinge axis)");
			JointLimit limit = joint.GetMinLimit();
			if (DrawLimit("Min", limit, true, -180.0f, 180.0f)) joint.SetMinLimit(limit);
			limit = joint.GetMaxLimit();
			if (DrawLimit("Max", limit, true, -180.0f, 180.0f)) joint.SetMaxLimit(limit);

			Quanta::JointMotor motor = joint.GetMotor();
			if (DrawMotor(motor, true))
				joint.SetMotor(motor);
		}

		void DrawSliderJoint(const Quanta::SliderJointRef& joint)
		{
			using Quanta::JointLimit;

			Row("Type", "Slider");
			DrawConnected(joint.GetConnectedBody());
			Row("Position", "%.3f m", joint.GetPosition());
			Row("Velocity", "%.3f m/s", joint.GetVelocity());
			Row("At limit", joint.IsAtMinLimit() ? "min" : (joint.IsAtMaxLimit() ? "max" : "-"));
			Row("Sideways error", "%.4f m", joint.GetSidewaysError());
			Row("Rotation error", "%.2f deg", joint.GetRotationError() * kRadToDeg);
			DrawAnchors(joint);

			float compliance = joint.GetCompliance();
			if (DrawCompliance("Compliance", compliance))
				joint.SetCompliance(compliance);

			float linearDamping = joint.GetLinearDamping();
			if (DrawDamping("Linear damping", linearDamping))
				joint.SetLinearDamping(linearDamping);

			float angularDamping = joint.GetAngularDamping();
			if (DrawDamping("Angular damping", angularDamping))
				joint.SetAngularDamping(angularDamping);

			ImGui::TextDisabled("Limits (the distance along the slide axis)");
			JointLimit limit = joint.GetMinLimit();
			if (DrawLimit("Min", limit, false, -100.0f, 100.0f)) joint.SetMinLimit(limit);
			limit = joint.GetMaxLimit();
			if (DrawLimit("Max", limit, false, -100.0f, 100.0f)) joint.SetMaxLimit(limit);

			Quanta::JointMotor motor = joint.GetMotor();
			if (DrawMotor(motor, false))
				joint.SetMotor(motor);
		}

		// A collapsible node for one joint.
		template <typename DrawFn>
		void JointNode(Quanta::JointHandle handle, int& shown, DrawFn&& draw)
		{
			shown++;
			if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
			{
				draw();
				ImGui::TreePop();
			}
		}

		// The joints whose main body is this rigidbody. A joint shows on its main body only, not on the connected one.
		// Each joint type's reference is only valid for joints of that type, so trying them in turn finds the type.
		void DrawRigidbodyJoints(Quanta::PhysicsWorld& world, Quanta::RigidbodyHandle body)
		{
			using namespace Quanta;

			ImGui::SeparatorText("Joints");

			const RigidbodyRef bodyRef = world.GetReference(body);
			int shown = 0;

			for (auto handle : bodyRef.GetAttachedJoints())
			{
				ImGui::PushID((int)handle);

				if (const DistanceJointRef joint = world.GetJointReference<DistanceJointRef>(handle); joint.IsValid())
				{
					// Soft-rigid distance joints show on the softbody, their main body.
					if (joint.GetType() == JointType::DistanceRigidRigid && joint.GetEndA().rigidbody == body)
						JointNode(handle, shown, [&]() { DrawDistanceJoint(joint); });
				}
				else if (const FixedJointRef joint = world.GetJointReference<FixedJointRef>(handle); joint.IsValid())
				{
					if (joint.GetBody() == body)
						JointNode(handle, shown, [&]() { DrawFixedJoint(joint); });
				}
				else if (const BallJointRef joint = world.GetJointReference<BallJointRef>(handle); joint.IsValid())
				{
					if (joint.GetBody() == body)
						JointNode(handle, shown, [&]() { DrawBallJoint(joint); });
				}
				else if (const HingeJointRef joint = world.GetJointReference<HingeJointRef>(handle); joint.IsValid())
				{
					if (joint.GetBody() == body)
						JointNode(handle, shown, [&]() { DrawHingeJoint(joint); });
				}
				else if (const SliderJointRef joint = world.GetJointReference<SliderJointRef>(handle); joint.IsValid())
				{
					if (joint.GetBody() == body)
						JointNode(handle, shown, [&]() { DrawSliderJoint(joint); });
				}

				ImGui::PopID();
			}

			if (shown == 0)
				ImGui::TextDisabled("None. (A joint shows on its main body only.)");
		}

		// The joints whose main body is this softbody.
		void DrawSoftbodyJoints(Quanta::PhysicsWorld& world, Quanta::SoftbodyHandle body)
		{
			using namespace Quanta;

			ImGui::SeparatorText("Joints");

			int shown = 0;

			for (const JointHandle handle : world.GetReference(body).GetAttachedJoints())
			{
				ImGui::PushID((int)handle);

				// End A is always a particle for the soft distance joints: the joint shows on that particle's softbody.
				if (const DistanceJointRef joint = world.GetJointReference<DistanceJointRef>(handle); joint.IsValid())
				{
					if (joint.GetType() != JointType::DistanceRigidRigid && joint.GetEndA().softbody == body)
						JointNode(handle, shown, [&]() { DrawDistanceJoint(joint); });
				}

				ImGui::PopID();
			}

			if (shown == 0)
				ImGui::TextDisabled("None. (A joint shows on its main body only.)");
		}
	}

	void InspectorPanel::DrawContent(ApplicationContext& context)
	{
		Quanta::PhysicsWorld* world = context.physicsWorld;

		if (world == nullptr)
		{
			ImGui::TextDisabled("The current demo has no physics world.");
			return;
		}

		if (!context.hasSelection || !ColliderExists(*world, context.selectedCollider))
		{
			context.hasSelection = false;
			ImGui::TextDisabled("Left click a body to inspect it. Escape clears the selection.");
			return;
		}

		const Quanta::ColliderHandle handle = context.selectedCollider;

		// TODO: no public API for colliders yet (the collider's owner).
		const Quanta::OwnerHandle owner = world->colliders.colliders[handle].owner;

		switch (owner.GetOwnerType())
		{
		case Quanta::OwnerType::Rigidbody:
			if (world->GetReference(Quanta::RigidbodyHandle(owner.GetOwnerHandle())).IsValid())
				DrawRigidbody(*world, owner.GetOwnerHandle());
			break;

		case Quanta::OwnerType::Softbody:
			if (world->GetReference(Quanta::SoftbodyHandle(owner.GetOwnerHandle())).IsValid())
				DrawSoftbody(*world, owner.GetOwnerHandle());
			break;

		default:
			ImGui::SeparatorText("Static collider");
			ImGui::TextDisabled("No body: it doesn't move.");
			break;
		}

		DrawCollider(*world, handle);
		DrawSurfaceMaterial(*world, handle);
	}

	// ------ Rigidbody ------

	void InspectorPanel::DrawRigidbody(Quanta::PhysicsWorld& world, int bodyHandle)
	{
		using namespace Quanta;

		const RigidbodyRef body = world.GetReference(RigidbodyHandle(bodyHandle));

		ImGui::SeparatorText("Rigidbody");
		Row("Handle", "%d", bodyHandle);

		// ---- Mass properties ----

		bool kinematic = body.IsKinematic();
		if (ImGui::Checkbox("Kinematic", &kinematic))
			body.SetIsKinematic(kinematic);
		ImGui::SetItemTooltip("Moves only by its velocity; nothing pushes it. Its mass and inertia are kept for when it's switched back.");

		float mass = body.GetMass();
		if (ImGui::DragFloat("Mass", &mass, 0.01f, 0.001f, 10000.0f, "%.3f kg", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic))
			body.SetMass(mass);
		ImGui::SetItemTooltip("An automatic inertia tensor scales with it; a custom one is kept as set.");

		int detectionMode = (int)body.GetCollisionDetectionMode();
		if (ImGui::Combo("Collision detection", &detectionMode, kCollisionDetectionModeNames, IM_ARRAYSIZE(kCollisionDetectionModeNames)))
			body.SetCollisionDetectionMode((CollisionDetectionMode)detectionMode);

		// Centre of mass: relative to the body's origin. Editing it makes it custom.
		bool automaticCenter = body.GetIsAutomaticCenterOfMassEnabled();
		if (ImGui::Checkbox("Automatic center of mass", &automaticCenter))
			body.SetAutomaticCenterOfMass(automaticCenter);
		ImGui::SetItemTooltip("On: follows the colliders. Off: kept where it is (or where you set it).");

		const Math::Vector3 centerOfMass = body.GetCenterOfMass();
		float center[3] = { centerOfMass.x, centerOfMass.y, centerOfMass.z };
		if (ImGui::DragFloat3("Center of mass", center, 0.005f, 0.0f, 0.0f, "%.3f"))
			body.SetCenterOfMass(Math::Vector3(center[0], center[1], center[2]));
		ImGui::SetItemTooltip("Relative to the body's origin. Editing it turns the automatic center of mass off.");

		const Math::Vector3 worldCenter = body.GetWorldCenterOfMass();
		Row("World center", "%.3f %.3f %.3f", worldCenter.x, worldCenter.y, worldCenter.z);

		// Inertia: about the centre of mass, the mass included. Editing it makes it custom.
		bool automaticInertia = body.GetIsAutomaticInertiaTensorEnabled();
		if (ImGui::Checkbox("Automatic inertia tensor", &automaticInertia))
			body.SetAutomaticInertiaTensor(automaticInertia);
		ImGui::SetItemTooltip("On: follows the colliders and the mass. Off: kept as it is (or as you set it).");

		const InertiaTensor inertia = body.GetInertiaTensor();
		float moments[3] = { inertia.inertiaTensor.x, inertia.inertiaTensor.y, inertia.inertiaTensor.z };
		const Math::Vector3 inertiaEuler = inertia.inertiaTensorRotation.ToEuler();
		float inertiaAngles[3] = { inertiaEuler.x, inertiaEuler.y, inertiaEuler.z };

		bool inertiaChanged = ImGui::DragFloat3("Inertia", moments, 0.001f, 0.0001f, 10000.0f, "%.4f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
		ImGui::SetItemTooltip("The principal moments (kg m^2) about the center of mass. Editing it turns the automatic inertia tensor off.");
		inertiaChanged |= ImGui::DragFloat3("Inertia rotation", inertiaAngles, 0.5f, 0.0f, 0.0f, "%.1f deg");
		ImGui::SetItemTooltip("The principal axes, relative to the body's origin.");

		if (inertiaChanged)
			body.SetInertiaTensor(Math::Vector3(moments[0], moments[1], moments[2]), Math::Quaternion::Euler(inertiaAngles[0], inertiaAngles[1], inertiaAngles[2]));

		// --- Motion Locks ---

		MotionLocks locks = body.GetMotionLocks();
		bool locksChanged = false;

		ImGui::BeginDisabled(body.IsKinematic());

		ImGui::TextDisabled("Linear Locks:");
		ImGui::PushID("LinearLocks");
		locksChanged |= ImGui::Checkbox("X", &locks.linearX);
		ImGui::SameLine();
		locksChanged |= ImGui::Checkbox("Y", &locks.linearY);
		ImGui::SameLine();
		locksChanged |= ImGui::Checkbox("Z", &locks.linearZ);
		ImGui::PopID();

		ImGui::TextDisabled("Angular Locks:");
		ImGui::PushID("AngularLocks");
		locksChanged |= ImGui::Checkbox("X", &locks.angularX);
		ImGui::SameLine();
		locksChanged |= ImGui::Checkbox("Y", &locks.angularY);
		ImGui::SameLine();
		locksChanged |= ImGui::Checkbox("Z", &locks.angularZ);
		ImGui::PopID();

		ImGui::EndDisabled();

		if (locksChanged)
			body.SetMotionLocks(locks);

		// ---- Pose and velocity ----
		ImGui::Separator();

		// Setting the pose also moves the colliders, so a move shows (and collides) while paused too.
		const Math::Pose pose = body.GetPose();

		float position[3] = { pose.position.x, pose.position.y, pose.position.z };
		if (ImGui::DragFloat3("Position", position, 0.01f, 0.0f, 0.0f, "%.3f"))
			body.SetPose(Math::Pose(Math::Vector3(position[0], position[1], position[2]), pose.rotation));

		const Math::Vector3 euler = pose.rotation.ToEuler();
		float angles[3] = { euler.x, euler.y, euler.z };
		if (ImGui::DragFloat3("Rotation", angles, 0.5f, 0.0f, 0.0f, "%.1f deg"))
			body.SetPose(Math::Pose(pose.position, Math::Quaternion::Euler(angles[0], angles[1], angles[2])));
		ImGui::SetItemTooltip("Drag to turn the body around the world axes.");

		Row("Rotation (quat)", "%.3f %.3f %.3f %.3f", pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w);

		if (ImGui::Button("Reset rotation"))
			body.SetPose(Math::Pose(pose.position, Math::Quaternion::Identity()));

		// Gravity scale
		float gScale = body.GetGravityScale();
		if (ImGui::DragFloat("Gravity Scale", &gScale, 0.02f, -1.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
			body.SetGravityScale(gScale);

		// Velocities.
		const Math::Vector3 linear = body.GetLinearVelocity();
		float linearValues[3] = { linear.x, linear.y, linear.z };
		if (ImGui::DragFloat3("Velocity", linearValues, 0.05f, 0.0f, 0.0f, "%.3f m/s"))
			body.SetLinearVelocity(Math::Vector3(linearValues[0], linearValues[1], linearValues[2]));

		float linDamp = body.GetLinearDamping();
		if (ImGui::DragFloat("Linear Damping", &linDamp, 0.01f, 0.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
			body.SetLinearDamping(linDamp);

		const Math::Vector3 angular = body.GetAngularVelocity();
		float angularValues[3] = { angular.x, angular.y, angular.z };
		if (ImGui::DragFloat3("Angular velocity", angularValues, 0.05f, 0.0f, 0.0f, "%.3f rad/s"))
			body.SetAngularVelocity(Math::Vector3(angularValues[0], angularValues[1], angularValues[2]));

		float angDamp = body.GetAngularDamping();
		if (ImGui::DragFloat("Angular Damping", &angDamp, 0.01f, 0.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
			body.SetAngularDamping(angDamp);

		if (ImGui::Button("Stop"))
		{
			body.SetLinearVelocity(Math::Vector3::Zero());
			body.SetAngularVelocity(Math::Vector3::Zero());
		}
		ImGui::SetItemTooltip("Zero both velocities.");

		ImGui::TextDisabled("Velocity: %.3f", body.GetAngularVelocity().Length() + body.GetLinearVelocity().Length());

		// ----- Sleeping -----
		if (world.GetWorldOptions().enableSleeping)
		{
			ImGui::Separator();

			float sleepVelocity = body.GetSleepVelocityThreshold();
			if (ImGui::DragFloat("Sleep velocity", &sleepVelocity, 0.001f, 0.0f, 1.0f, "%.3f m/s", ImGuiSliderFlags_AlwaysClamp))
				body.SetSleepVelocityThreshold(sleepVelocity);
			ImGui::SetItemTooltip("Slower than this on average over the sleep time, the body may sleep.");

			float sleepTime = body.GetSleepTime();
			if (ImGui::DragFloat("Sleep time", &sleepTime, 0.01f, 0.0f, 5.0f, "%.2f s", ImGuiSliderFlags_AlwaysClamp))
				body.SetSleepTime(sleepTime);
			ImGui::SetItemTooltip("How long the body must stay under the sleep velocity to become a sleep candidate.");

			Row("Sleep Candidate: ", world.IsSleepCandidate(RigidbodyHandle(bodyHandle)) ? "yes" : "no");
			Row("Sleeping: ", body.IsSleeping() ? "yes" : "no");

			if (ImGui::Button("Wake Up"))
			{
				body.WakeUp();
			}
		}

		// ----- Joints -----
		DrawRigidbodyJoints(world, RigidbodyHandle(bodyHandle));
	}

	// ------ Softbody ------

	void InspectorPanel::DrawSoftbody(Quanta::PhysicsWorld& world, int bodyHandle)
	{
		using namespace Quanta;

		const SoftbodyRef ref = world.GetReference(SoftbodyHandle(bodyHandle));

		ImGui::SeparatorText("Softbody");
		Row("Handle", "%d", bodyHandle);
		Row("Particles", "%d", ref.ParticleCount());
		Row("Distance constraints", "%d", ref.DistanceConstraintCount());
		Row("TetrahedronVolume constraints", "%d", ref.TetrahedronVolumeConstraintCount());
		Row("DihedralBend constraints", "%d", ref.DihedralBendConstraintCount());
		Row("SegmentBend constraints", "%d", ref.SegmentBendConstraintCount());


		// Where it is: the average of its particles. Moving a whole softbody has no engine function yet: read-only.
		const Particle* particles = ref.GetInternalParticles();
		const int particleCount = ref.ParticleCount();
		Math::Vector3 center = Math::Vector3::Zero();
		for (int i = 0; i < particleCount; i++)
			center = center + particles[i].pos;
		if (particleCount > 0)
			center = center * (1.0f / (float)particleCount);
		Row("Center", "%.3f %.3f %.3f", center.x, center.y, center.z);

		if (ImGui::Button("Stop Motion"))
		{
			ref.StopMotion();
		}

		// Damping: read every substep, so a change takes effect straight away.
		float partDamp = ref.GetDamping();
		if (ImGui::DragFloat("Particle damping", &partDamp, 0.01f, 0.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
			ref.SetDamping(partDamp);
		ImGui::SetItemTooltip("Fraction of the particles' velocity lost per second.");
		
		// Gravity scale
		float gScale = ref.GetGravityScale();
		if (ImGui::DragFloat("Gravity Scale", &gScale, 0.02f, -1.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
			ref.SetGravityScale(gScale);

		// Materials: the constraints' compliance (inverse stiffness). 0 = rigid; larger = softer.
		// Applied to the constraints at the start of the next step, so not while paused.
		const int materialCount = ref.GetMaterialCount();
		for (int m = 0; m < materialCount; m++)
		{
			ImGui::PushID(m);

			if (materialCount > 1)
				ImGui::Text("Material %d", m);

			SoftPhysicsMaterialDescription material = ref.GetMaterial(m);
			bool changed = false;

			if (ref.DistanceConstraintCount() > 0)
			{
				changed |= ImGui::DragFloat("Distance compliance", &material.distanceConstraintCompliance, 0.00001f, 0.0f, 1.0f, "%.6f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Resistance to stretching: 0 doesn't stretch, larger stretches more easily.");
			}

			if (ref.TetrahedronVolumeConstraintCount())
			{
				changed |= ImGui::DragFloat("Tetrahedron Volume compliance", &material.tetrahedronVolumeConstraintCompliance, 0.00001f, 0.0f, 1.0f, "%.6f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Resistance to being compressed: 0 keeps its volume exactly, larger squishes more easily.");
			}
			
			if (ref.DihedralBendConstraintCount() > 0)
			{
				changed |= ImGui::DragFloat("Dihedral Bend compliance", &material.dihedralBendConstraintCompliance, 1.0f, 0.0f, 1000.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Resistance to being bend: 0 keeps its triangles angles exactly, larger bends more easily.");
			}

			if (ref.SegmentBendConstraintCount() > 0)
			{
				changed |= ImGui::DragFloat("Segment Bend compliance", &material.segmentBendConstraintCompliance, 1.0f, 0.0f, 100.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Resistance to being bend: 0 keeps its angles exactly, larger bends more easily.");
			}

			if (ref.TetrahedronElasticityConstraintCount() > 0)
			{
				changed |= ImGui::DragFloat("Young's modulus (Pa)", &material.tetrahedronElasticityYoungModulus, 100.0f, 100.0f, 10000000.0f, "%.0f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Stiffness of the elasticity tetrahedra: larger resists stretching and shearing more.");

				changed |= ImGui::DragFloat("Poisson ratio", &material.tetrahedronElasticityPoissonRatio, 0.001f, 0.01f, 0.49f, "%.3f", ImGuiSliderFlags_AlwaysClamp);
				ImGui::SetItemTooltip("How much the volume is kept when squashed: lower lets it lose volume.");

				changed |= ImGui::DragFloat("Hydrostatic damping (s)", &material.tetrahedronElasticityHydrostaticDamping, 0.0001f, 0.0f, 0.1f, "%.5f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Damps how fast the volume changes: 0 is undamped, larger makes squashing and recovering slower.");

				changed |= ImGui::DragFloat("Deviatoric damping (s)", &material.tetrahedronElasticityDeviatoricDamping, 0.0001f, 0.0f, 0.1f, "%.5f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
				ImGui::SetItemTooltip("Damps how fast the shape changes: 0 wobbles freely, larger settles faster but can look like honey.");
			}

			if (changed)
				ref.SetMaterial(m, material);

			ImGui::PopID();
		}

		ImGui::TextDisabled("Compliance changes apply at the next step.");

		// ----- Sleeping -----
		if (world.GetWorldOptions().enableSleeping)
		{
			ImGui::Separator();

			float sleepVelocity = ref.GetSleepVelocityThreshold();
			if (ImGui::DragFloat("Sleep velocity", &sleepVelocity, 0.001f, 0.0f, 1.0f, "%.3f m/s", ImGuiSliderFlags_AlwaysClamp))
				ref.SetSleepVelocityThreshold(sleepVelocity);
			ImGui::SetItemTooltip("Particles slower than this on average over the sleep time let the body sleep.");

			float sleepTime = ref.GetSleepTime();
			if (ImGui::DragFloat("Sleep time", &sleepTime, 0.01f, 0.0f, 5.0f, "%.2f s", ImGuiSliderFlags_AlwaysClamp))
				ref.SetSleepTime(sleepTime);
			ImGui::SetItemTooltip("How long the particles must stay under the sleep velocity to become a sleep candidate.");

			Row("Sleep Candidate: ", world.IsSleepCandidate(SoftbodyHandle(bodyHandle)) ? "yes" : "no");
			Row("Sleeping: ", ref.IsSleeping() ? "yes" : "no");

			if (ImGui::Button("Wake Up"))
			{
				ref.WakeUp();
			}
		}

		DrawSoftbodyJoints(world, SoftbodyHandle(bodyHandle));
	}

	// ------ Collider ------

	void InspectorPanel::DrawCollider(Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle)
	{
		using namespace Quanta;

		ColliderRef collider = world.GetReference(handle);
		ShapeHandle colShapeHandle = collider.GetShape();

		ImGui::SeparatorText("Collider");
		Row("Handle", "%d", (int)handle);
		Row("Type", "%s", kShapeTypeNames[(int)colShapeHandle.GetShapeType()]);

		if (colShapeHandle.GetShapeType() == ShapeType::SoftbodyParticles)
		{
			const auto shape = world.GetShapeReference<SoftbodyParticlesShapeRef>(colShapeHandle);
			DrawSoftShapeCommon(shape);
		}
		else if (colShapeHandle.GetShapeType() == ShapeType::SoftbodySegments)
		{
			const auto shape = world.GetShapeReference<SoftbodySegmentsShapeRef>(colShapeHandle);
			DrawSoftShapeCommon(shape);
			Row("Segments", "%u", shape.GetSegmentCount());
		}
		else if (colShapeHandle.GetShapeType() == ShapeType::SoftbodyTriangles)
		{
			const auto shape = world.GetShapeReference<SoftbodyTrianglesShapeRef>(colShapeHandle);
			DrawSoftShapeCommon(shape);
			Row("Triangles", "%u", shape.GetTriangleCount());

			bool doubleSided = shape.IsDoubleSided();
			if (ImGui::Checkbox("Double sided", &doubleSided))
				shape.SetDoubleSided(doubleSided);
			ImGui::SetItemTooltip("Whether the triangles collide from both sides, or from their front only.");
		}
		else
		{
			const Math::Pose pose = collider.GetLocalPose();

			float position[3] = { pose.position.x, pose.position.y, pose.position.z };
			if (ImGui::DragFloat3("Collider Position", position, 0.01f, 0.0f, 0.0f, "%.3f"))
				collider.SetLocalPose(Math::Pose(Math::Vector3(position[0], position[1], position[2]), pose.rotation));
			ImGui::SetItemTooltip("Local position of the collider, relative to the body origin.");

			const Math::Vector3 euler = pose.rotation.ToEuler();
			float angles[3] = { euler.x, euler.y, euler.z };
			if (ImGui::DragFloat3("Collider Rotation", angles, 0.5f, 0.0f, 0.0f, "%.1f deg"))
				collider.SetLocalPose(Math::Pose(pose.position, Math::Quaternion::Euler(angles[0], angles[1], angles[2])));
			ImGui::SetItemTooltip("Local roation of the collider, relative to the body origin.");

			switch (colShapeHandle.GetShapeType())
			{
			case ShapeType::Box:
			{
				const auto box = world.GetShapeReference<BoxShapeRef>(colShapeHandle);
				ImGui::BeginDisabled(!DrawShapeUsers(box));

				const Math::Vector3 extents = box.GetExtents();
				float size[3] = { extents.x, extents.y, extents.z };
				if (ImGui::DragFloat3("Box extents", size, 0.01f, 0.01f, 100.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
					box.SetExtents(Math::Vector3(size[0], size[1], size[2]));
				ImGui::SetItemTooltip("Full width, height and length.");

				ImGui::EndDisabled();
				break;
			}
			case ShapeType::Sphere:
			{
				const auto sphere = world.GetShapeReference<SphereShapeRef>(colShapeHandle);
				ImGui::BeginDisabled(!DrawShapeUsers(sphere));

				float radius = sphere.GetRadius();
				if (ImGui::DragFloat("Sphere radius", &radius, 0.005f, 0.01f, 50.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
					sphere.SetRadius(radius);

				ImGui::EndDisabled();
				break;
			}
			case ShapeType::Capsule:
			{
				const auto capsule = world.GetShapeReference<CapsuleShapeRef>(colShapeHandle);
				ImGui::BeginDisabled(!DrawShapeUsers(capsule));

				float radius = capsule.GetRadius();
				if (ImGui::DragFloat("Capsule radius", &radius, 0.005f, 0.01f, 50.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
					capsule.SetRadius(radius);

				float height = capsule.GetHeight();
				if (ImGui::DragFloat("Capsule height", &height, 0.01f, 0.0f, 100.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
					capsule.SetHeight(height);
				ImGui::SetItemTooltip("The height of the cylinder part, without the caps.");

				ImGui::EndDisabled();
				break;
			}
			case ShapeType::ConvexHull:
			{
				const auto hull = world.GetShapeReference<ConvexHullShapeRef>(colShapeHandle);
				DrawShapeUsers(hull);
				Row("Shape", "Convex hull  %d vertices, %d faces, %d edges", hull.GetVertexCount(), hull.GetFaceCount(), hull.GetEdgeCount());
				break;
			}
			case ShapeType::TriangleMesh:
			{
				const auto mesh = world.GetShapeReference<TriangleMeshShapeRef>(colShapeHandle);
				DrawShapeUsers(mesh);
				Row("Shape", "Triangle mesh  %u vertices, %u triangles", mesh.GetVertexCount(), mesh.GetTriangleCount());
				break;
			}
			case ShapeType::HeightField:
			{
				const auto field = world.GetShapeReference<HeightFieldShapeRef>(colShapeHandle);
				DrawShapeUsers(field);
				Row("Shape", "Height field  %u x %u samples, %u triangles", field.GetCountX(), field.GetCountZ(), field.GetTriangleCount());
				break;
			}
			default:
				Row("Shape", "?");
				break;
			}
		}

		// The collision matrix and the narrow phase read these every substep.
		int layer = collider.GetLayer();
		if (ImGui::SliderInt("Layer", &layer, 0, 31, "%d", ImGuiSliderFlags_AlwaysClamp))
			collider.SetLayer((uint8_t)layer);

		bool isTrigger = collider.GetIsTrigger();
		if (ImGui::Checkbox("Trigger", &isTrigger))
			collider.SetIsTrigger(isTrigger);
	}

	void InspectorPanel::DrawSurfaceMaterial(Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle)
	{
		using namespace Quanta;

		const SurfaceMaterialHandle materialHandle = world.colliders.colliders[handle].surfaceMaterial;
		if (!world.surfaceMaterials.MaterialExists(materialHandle))
			return;

		ImGui::SeparatorText("Surface material");

		// Shared: editing it changes every collider that uses it.
		const int users = CountMaterialUsers(world, materialHandle);
		Row("Handle", "%d", (int)materialHandle);
		Row("Used by", "%d collider%s", users, users == 1 ? "" : "s");
		if (users > 1)
			ImGui::TextColored(ImVec4(0.95f, 0.75f, 0.30f, 1.0f), "Shared: changes apply to all %d colliders.", users);

		// Read and written through the world.
		SurfaceMaterialDescription desc = world.GetDescription(materialHandle);

		bool changed = false;
		changed |= ImGui::DragFloat("Static friction", &desc.staticFriction, 0.01f, 0.0f, 2.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::DragFloat("Kinetic friction", &desc.kineticFriction, 0.01f, 0.0f, 2.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::DragFloat("Restitution", &desc.restitution, 0.01f, 0.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::DragFloat("Rolling resistance", &desc.rollingResistance, 0.001f, 0.0f, 1.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp);
		changed |= CombineCombo("Friction combine", desc.frictionCombine);
		changed |= CombineCombo("Restitution combine", desc.restitutionCombine);
		changed |= CombineCombo("Rolling Resistance combine", desc.rollingCombine);

		if (changed)
			world.Update(materialHandle, desc);
	}
}
