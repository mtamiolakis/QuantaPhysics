#include "InspectorPanel.h"

#include <Quanta.h>
#include <Application/ApplicationContext.h>

#include <imgui.h>

#include <algorithm>
#include <cstdarg>
#include <vector>

namespace QuantaRenderer::UI
{
	namespace
	{
		const char* kCollisionTypeNames[] = { "Particles", "Surface particles", "Surface triangles" };

		// Names in CombineMode's order.
		const char* const kCombineModeNames[] = { "Average", "Geometric mean", "Minimum", "Multiply", "Maximum" };

		// Is the collider still in the world? A selected body may have been removed since it was clicked and reentered.
		bool ColliderExists(const Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle)
		{
			bool found = false;
			auto all = [](const Quanta::Math::Bounds&) { return true; };
			auto find = [&](Quanta::ColliderHandle c) { if (c == handle) { found = true; return false; } return true; };

			world.broadPhase.Query(all, find);

			return found;
		}

		int CountMaterialUsers(const Quanta::PhysicsWorld& world, Quanta::SurfaceMaterialHandle material)
		{
			int count = 0;
			auto all = [](const Quanta::Math::Bounds&) { return true; };
			auto tally = [&](Quanta::ColliderHandle c)
			{
				if ((int)world.colliders.colliders[c].surfaceMaterial == (int)material)
					count++;
				return true;
			};

			world.broadPhase.Query(all, tally);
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

		// Do this to enable moving/removing during paused simulation.
		void RefreshRigidColliders(Quanta::PhysicsWorld& world)
		{
			world.colliders.UpdateRigidbodyColliders(world.rigidbodies, world.shapes, world.broadPhase, world.options.contactOffset, 0.0f);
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
		// The solver reads these values every substep, so edits apply straight away.

		const char* const kSwingShapeNames[] = { "Cone", "Pyramid" };

		void DrawCompliance(const char* label, float& compliance)
		{
			ImGui::DragFloat(label, &compliance, 0.00001f, 0.0f, 1.0f, "%.6f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("0: rigid. Larger: softer, springy.");
		}

		void DrawDamping(const char* label, float& damping)
		{
			ImGui::DragFloat(label, &damping, 1.0f, 0.0f, 10000.0f, "%.1f /s", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("How fast relative motion across the joint dies out. 0: none.");
		}

		void DrawConnected(Quanta::RigidbodyHandle body)
		{
			if (body.IsValid())
				Row("Connected body", "%d", (int)body);
			else
				Row("Connected body", "World");
		}

		// One side of an angle limit: on/off, the angle, its compliance.
		void DrawLimit(const char* label, Quanta::JointLimit& limit, float minDegrees, float maxDegrees)
		{
			ImGui::PushID(label);

			ImGui::Checkbox("##enabled", &limit.enabled);
			ImGui::SameLine();

			ImGui::BeginDisabled(!limit.enabled);
			ImGui::SliderAngle(label, &limit.limit, minDegrees, maxDegrees);
			ImGui::Indent();
			DrawCompliance("Compliance", limit.compliance);
			ImGui::Unindent();
			ImGui::EndDisabled();

			ImGui::PopID();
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

		// Edited through the joint's reference: it keeps min <= max, and converts nothing the Inspector would get wrong.
		void DrawDistanceJoint(const Quanta::DistanceJointRef& joint)
		{
			Row("Type", "Distance");
			DrawDistanceEnd("End A", joint.GetEndA());
			DrawDistanceEnd("End B", joint.GetEndB());
			Row("Distance", "%.3f m", joint.GetDistance());

			float range[2] = { joint.GetMinDistance(), joint.GetMaxDistance() };
			if (ImGui::DragFloat2("Min / max", range, 0.01f, 0.0f, 100.0f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
				joint.SetRange(range[0], std::max(range[0], range[1]));
			ImGui::SetItemTooltip("Equal: a rod (or a spring, with compliance). Min below max: a rope, slack in between.");

			float compliance = joint.GetCompliance();
			DrawCompliance("Compliance", compliance);
			joint.SetCompliance(compliance);

			float damping = joint.GetDamping();
			DrawDamping("Damping", damping);
			joint.SetDamping(damping);
		}

		void DrawFixedJoint(Quanta::FixedJoint& joint)
		{
			Row("Type", "Fixed");
			DrawConnected(joint.bodyB);
			DrawCompliance("Compliance", joint.compliance);
			DrawDamping("Linear damping", joint.linearDamping);
			DrawDamping("Angular damping", joint.angularDamping);
		}

		void DrawBallJoint(Quanta::BallJoint& joint)
		{
			Row("Type", "Ball");
			DrawConnected(joint.bodyB);
			DrawCompliance("Compliance", joint.compliance);
			DrawDamping("Linear damping", joint.linearDamping);

			int shape = (int)joint.swingShape;
			if (ImGui::Combo("Swing shape", &shape, kSwingShapeNames, IM_ARRAYSIZE(kSwingShapeNames)))
				joint.swingShape = (Quanta::BallJointDescription::SwingShape)shape;

			ImGui::TextDisabled("Swing (tilting the joint's x axis)");
			DrawLimit("Around y, min", joint.swingYMin, -180.0f, 0.0f);
			DrawLimit("Around y, max", joint.swingYMax, 0.0f, 180.0f);
			DrawLimit("Around z, min", joint.swingZMin, -180.0f, 0.0f);
			DrawLimit("Around z, max", joint.swingZMax, 0.0f, 180.0f);

			ImGui::TextDisabled("Twist (about the joint's x axis)");
			DrawLimit("Twist min", joint.twistMin, -180.0f, 0.0f);
			DrawLimit("Twist max", joint.twistMax, 0.0f, 180.0f);
		}

		const char* const kMotorModeNames[] = { "Off", "Velocity", "Position" };

		void DrawHingeJoint(Quanta::HingeJoint& joint)
		{
			Row("Type", "Hinge");
			DrawConnected(joint.bodyB);
			DrawCompliance("Compliance", joint.compliance);
			DrawDamping("Linear damping", joint.linearDamping);
			DrawDamping("Angular damping", joint.angularDamping);

			ImGui::TextDisabled("Limits (the angle about the hinge axis)");
			DrawLimit("Min", joint.minLimit, -180.0f, 180.0f);
			DrawLimit("Max", joint.maxLimit, -180.0f, 180.0f);

			ImGui::TextDisabled("Motor");
			int mode = (int)joint.motor.mode;
			if (ImGui::Combo("Mode", &mode, kMotorModeNames, IM_ARRAYSIZE(kMotorModeNames)))
				joint.motor.mode = (Quanta::JointMotor::Mode)mode;

			ImGui::BeginDisabled(joint.motor.mode == Quanta::JointMotor::Mode::Off);
			if (joint.motor.mode == Quanta::JointMotor::Mode::Position)
				ImGui::SliderAngle("Target angle", &joint.motor.target, -180.0f, 180.0f);
			else
				ImGui::DragFloat("Target speed", &joint.motor.target, 0.05f, -50.0f, 50.0f, "%.2f rad/s");
			ImGui::DragFloat("Max torque", &joint.motor.maxForce, 0.1f, 0.0f, 1000.0f, "%.1f N m", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			if (joint.motor.mode == Quanta::JointMotor::Mode::Position)
				DrawCompliance("Motor compliance", joint.motor.compliance);
			ImGui::EndDisabled();
		}

		// One side of a distance limit: on/off, the distance, its compliance.
		void DrawDistanceLimit(const char* label, Quanta::JointLimit& limit)
		{
			ImGui::PushID(label);

			ImGui::Checkbox("##enabled", &limit.enabled);
			ImGui::SameLine();

			ImGui::BeginDisabled(!limit.enabled);
			ImGui::DragFloat(label, &limit.limit, 0.01f, -100.0f, 100.0f, "%.3f m");
			ImGui::Indent();
			DrawCompliance("Compliance", limit.compliance);
			ImGui::Unindent();
			ImGui::EndDisabled();

			ImGui::PopID();
		}

		void DrawSliderJoint(Quanta::SliderJoint& joint)
		{
			Row("Type", "Slider");
			DrawConnected(joint.bodyB);
			DrawCompliance("Compliance", joint.compliance);
			DrawDamping("Linear damping", joint.linearDamping);
			DrawDamping("Angular damping", joint.angularDamping);

			ImGui::TextDisabled("Limits (the distance along the slide axis)");
			DrawDistanceLimit("Min", joint.minLimit);
			DrawDistanceLimit("Max", joint.maxLimit);

			ImGui::TextDisabled("Motor");
			int mode = (int)joint.motor.mode;
			if (ImGui::Combo("Mode", &mode, kMotorModeNames, IM_ARRAYSIZE(kMotorModeNames)))
				joint.motor.mode = (Quanta::JointMotor::Mode)mode;

			ImGui::BeginDisabled(joint.motor.mode == Quanta::JointMotor::Mode::Off);
			if (joint.motor.mode == Quanta::JointMotor::Mode::Position)
				ImGui::DragFloat("Target position", &joint.motor.target, 0.01f, -100.0f, 100.0f, "%.3f m");
			else
				ImGui::DragFloat("Target speed", &joint.motor.target, 0.01f, -50.0f, 50.0f, "%.2f m/s");
			ImGui::DragFloat("Max force", &joint.motor.maxForce, 0.1f, 0.0f, 10000.0f, "%.1f N", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			if (joint.motor.mode == Quanta::JointMotor::Mode::Position)
				DrawCompliance("Motor compliance", joint.motor.compliance);
			ImGui::EndDisabled();
		}

		// The joints whose main body is this rigidbody. A joint shows on its main body only, not on the connected one.
		void DrawRigidbodyJoints(Quanta::PhysicsWorld& world, Quanta::RigidbodyHandle body)
		{
			using namespace Quanta;

			ImGui::SeparatorText("Joints");

			std::vector<int> seen;   // a joint between a body and itself is listed twice
			int shown = 0;

			for (const JointHandle handle : world.rigidbodies.GetAttachedJoints(body))
			{
				if (std::find(seen.begin(), seen.end(), (int)handle) != seen.end())
					continue;
				seen.push_back((int)handle);

				const JointMemoryLocation& memLoc = world.joints.handleToMemoryLocation[handle];
				JointSet& set = world.joints.jointSets[memLoc.GetSetIndex()];
				const int index = memLoc.GetIndex();

				ImGui::PushID((int)handle);

				switch (memLoc.GetJointType())
				{
				case (int)JointType::DistanceRigidRigid:
				{
					const DistanceJointRef joint = world.GetJointReference<DistanceJointRef>(handle);
					if (joint.GetEndA().rigidbody != body)
						break;

					shown++;
					if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
					{
						DrawDistanceJoint(joint);
						ImGui::TreePop();
					}
					break;
				}
				case (int)JointType::FixedJoint:
				{
					FixedJoint& joint = set.GetTypeSet<FixedJoint>().joints[index];
					if (joint.bodyA != body)
						break;

					shown++;
					if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
					{
						DrawFixedJoint(joint);
						ImGui::TreePop();
					}
					break;
				}
				case (int)JointType::BallJoint:
				{
					BallJoint& joint = set.GetTypeSet<BallJoint>().joints[index];
					if (joint.bodyA != body)
						break;

					shown++;
					if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
					{
						DrawBallJoint(joint);
						ImGui::TreePop();
					}
					break;
				}
				case (int)JointType::HingeJoint:
				{
					HingeJoint& joint = set.GetTypeSet<HingeJoint>().joints[index];
					if (joint.bodyA != body)
						break;

					shown++;
					if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
					{
						DrawHingeJoint(joint);
						ImGui::TreePop();
					}
					break;
				}
				case (int)JointType::SliderJoint:
				{
					SliderJoint& joint = set.GetTypeSet<SliderJoint>().joints[index];
					if (joint.bodyA != body)
						break;

					shown++;
					if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
					{
						DrawSliderJoint(joint);
						ImGui::TreePop();
					}
					break;
				}
				default:
					break;   // Soft-rigid links show on the softbody, their main body.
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

			std::vector<int> seen;
			int shown = 0;

			for (const JointHandle handle : world.softbodies.GetAttachedJoints(body))
			{
				if (std::find(seen.begin(), seen.end(), (int)handle) != seen.end())
					continue;
				seen.push_back((int)handle);

				const JointMemoryLocation& memLoc = world.joints.handleToMemoryLocation[handle];
				JointSet& set = world.joints.jointSets[memLoc.GetSetIndex()];
				const int index = memLoc.GetIndex();

				ImGui::PushID((int)handle);

				switch (memLoc.GetJointType())
				{
				case (int)JointType::DistanceParticleRigid:
				case (int)JointType::DistanceParticleParticle:
				{
					// End A is always a particle for these: the joint shows on that particle's softbody.
					const DistanceJointRef joint = world.GetJointReference<DistanceJointRef>(handle);
					if (joint.GetEndA().softbody != body)
						break;

					shown++;
					if (ImGui::TreeNodeEx("joint", ImGuiTreeNodeFlags_DefaultOpen, "Joint %d", (int)handle))
					{
						DrawDistanceJoint(joint);
						ImGui::TreePop();
					}
					break;
				}
				default:
					break;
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
		const Quanta::Collider& collider = world->colliders.colliders[handle];

		switch (collider.owner.GetOwnerType())
		{
		case Quanta::OwnerType::Rigidbody:
			if (world->rigidbodies.RigidbodyExists(collider.owner.GetOwnerHandle()))
				DrawRigidbody(*world, collider.owner.GetOwnerHandle());
			break;

		case Quanta::OwnerType::Softbody:
			if (world->softbodies.SoftbodyExists(collider.owner.GetOwnerHandle()))
				DrawSoftbody(*world, collider.owner.GetOwnerHandle());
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

		Row("Mass", "%.3f kg", body.GetMass());
		Row("Kinematic", body.IsKinematic() ? "yes" : "no");

		const Math::Pose pose = body.GetPose();

		float position[3] = { pose.position.x, pose.position.y, pose.position.z };
		if (ImGui::DragFloat3("Position", position, 0.01f, 0.0f, 0.0f, "%.3f"))
		{
			body.SetPose(Math::Pose(Math::Vector3(position[0], position[1], position[2]), pose.rotation));
			RefreshRigidColliders(world);
		}

		const Math::Vector3 euler = pose.rotation.ToEuler();
		float angles[3] = { euler.x, euler.y, euler.z };
		if (ImGui::DragFloat3("Rotation", angles, 0.5f, 0.0f, 0.0f, "%.1f deg"))
		{
			body.SetPose(Math::Pose(pose.position, Math::Quaternion::Euler(angles[0], angles[1], angles[2])));
			RefreshRigidColliders(world);
		}
		ImGui::SetItemTooltip("Drag to turn the body around the world axes.");

		Row("Rotation (quat)", "%.3f %.3f %.3f %.3f", pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w);

		if (ImGui::Button("Reset rotation"))
		{
			body.SetPose(Math::Pose(pose.position, Math::Quaternion::Identity()));
			RefreshRigidColliders(world);
		}

		// Velocities.
		const Math::Vector3 linear = body.GetLinearVelocity();
		float linearValues[3] = { linear.x, linear.y, linear.z };
		if (ImGui::DragFloat3("Velocity", linearValues, 0.05f, 0.0f, 0.0f, "%.3f m/s"))
			body.SetLinearVelocity(Math::Vector3(linearValues[0], linearValues[1], linearValues[2]));

		const Math::Vector3 angular = body.GetAngularVelocity();
		float angularValues[3] = { angular.x, angular.y, angular.z };
		if (ImGui::DragFloat3("Angular velocity", angularValues, 0.05f, 0.0f, 0.0f, "%.3f rad/s"))
			body.SetAngularVelocity(Math::Vector3(angularValues[0], angularValues[1], angularValues[2]));

		if (ImGui::Button("Stop"))
		{
			body.SetLinearVelocity(Math::Vector3::Zero());
			body.SetAngularVelocity(Math::Vector3::Zero());
		}
		ImGui::SetItemTooltip("Zero both velocities.");

		DrawRigidbodyJoints(world, RigidbodyHandle(bodyHandle));
	}

	// ------ Softbody ------

	void InspectorPanel::DrawSoftbody(Quanta::PhysicsWorld& world, int bodyHandle)
	{
		using namespace Quanta;

		const SoftbodyRef ref = world.GetReference(SoftbodyHandle(bodyHandle));
		Softbody& body = world.softbodies.GetInternalSoftbody(SoftbodyHandle(bodyHandle));

		ImGui::SeparatorText("Softbody");
		Row("Handle", "%d", bodyHandle);
		Row("Particles", "%d", ref.ParticleCount());
		Row("Distance constraints", "%d", ref.DistanceConstraintCount());
		Row("Volume constraints", "%d", ref.VolumeConstraintCount());

		// Where it is: the average of its particles. Moving a whole softbody has no engine function yet: read-only.
		Math::Vector3 center = Math::Vector3::Zero();
		for (const Particle& particle : body.particles)
			center = center + particle.pos;
		if (!body.particles.empty())
			center = center * (1.0f / (float)body.particles.size());
		Row("Center", "%.3f %.3f %.3f", center.x, center.y, center.z);

		// Damping: read every substep, so a change takes effect straight away.
		ImGui::DragFloat("Particle damping", &body.particleDamping, 0.001f, 0.0f, 10.0f, "%.4f", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Fraction of the particles' velocity lost per second.");

		// Materials: the constraints' compliance (inverse stiffness). 0 = rigid; larger = softer.
		// Applied to the constraints at the start of the next step, so not while paused.
		const int materialCount = (int)body.physicsMaterials.size();
		for (int m = 0; m < materialCount; m++)
		{
			ImGui::PushID(m);

			if (materialCount > 1)
				ImGui::Text("Material %d", m);

			SoftPhysicsMaterialDescription material = ref.GetMaterial(m);
			bool changed = false;

			changed |= ImGui::DragFloat("Distance compliance", &material.distanceConstraintCompliance, 0.00001f, 0.0f, 1.0f, "%.6f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("Resistance to stretching: 0 doesn't stretch, larger stretches more easily.");

			changed |= ImGui::DragFloat("Volume compliance", &material.volumeConstraintCompliance, 0.00001f, 0.0f, 1.0f, "%.6f", ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_Logarithmic);
			ImGui::SetItemTooltip("Resistance to being compressed: 0 keeps its volume exactly, larger squishes more easily.");

			if (changed)
				ref.SetMaterial(m, material);

			ImGui::PopID();
		}

		ImGui::TextDisabled("Compliance changes apply at the next step.");

		DrawSoftbodyJoints(world, SoftbodyHandle(bodyHandle));
	}

	// ------ Collider ------

	void InspectorPanel::DrawCollider(Quanta::PhysicsWorld& world, const Quanta::ColliderHandle& handle)
	{
		using namespace Quanta;

		Collider& collider = world.colliders.colliders[handle];

		ImGui::SeparatorText("Collider");
		Row("Handle", "%d", (int)handle);

		if (collider.owner.GetOwnerType() == OwnerType::Softbody)
		{
			Softbody& body = world.softbodies.GetInternalSoftbody(SoftbodyHandle(collider.owner.GetOwnerHandle()));

			Row("Type", "%s", kCollisionTypeNames[(int)body.collision.collisionType]);
			Row("Self collision", body.collision.selfCollision ? "yes" : "no");

			// Contacts read it every substep.
			ImGui::DragFloat("Thickness", &body.collision.thickness, 0.001f, 0.001f, 0.5f, "%.3f m", ImGuiSliderFlags_AlwaysClamp);
			ImGui::SetItemTooltip("The particles' radius, or half the surface's thickness.");
		}
		else
		{
			switch (collider.shape.GetShapeType())
			{
			case ShapeType::Box:
			{
				const Box& box = world.shapes.Get<Box>(collider.shape);
				Row("Shape", "Box  %.3f x %.3f x %.3f m", 2.0f * box.halfExtents.x, 2.0f * box.halfExtents.y, 2.0f * box.halfExtents.z);
				break;
			}
			case ShapeType::Sphere:
			{
				const Sphere& sphere = world.shapes.Get<Sphere>(collider.shape);
				Row("Shape", "Sphere  r %.3f m", sphere.radius);
				break;
			}
			case ShapeType::Capsule:
			{
				const Capsule& capsule = world.shapes.Get<Capsule>(collider.shape);
				Row("Shape", "Capsule  r %.3f m, length %.3f m", capsule.radius, 2.0f * capsule.halfHeight);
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

		const SurfaceMaterial& material = world.surfaceMaterials.GetInternalMaterial(materialHandle);
		float staticFriction = material.staticFriction;
		float kineticFriction = material.kineticFriction;
		float restitution = material.restitution;
		float rollingResistance = material.rollingResistance;

		Quanta::CombineMode frictionCombine = material.frictionCombine;
		Quanta::CombineMode rollingCombine = material.rollingCombine;
		Quanta::CombineMode restitutionCombine = material.restitutionCombine;

		bool changed = false;
		changed |= ImGui::DragFloat("Static friction", &staticFriction, 0.01f, 0.0f, 2.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::DragFloat("Kinetic friction", &kineticFriction, 0.01f, 0.0f, 2.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::DragFloat("Restitution", &restitution, 0.01f, 0.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::DragFloat("Rolling resistance", &rollingResistance, 0.001f, 0.0f, 1.0f, "%.3f", ImGuiSliderFlags_AlwaysClamp);
		changed |= CombineCombo("Friction combine", frictionCombine);
		changed |= CombineCombo("Restitution combine", restitutionCombine);
		changed |= CombineCombo("Rolling Friction combine", rollingCombine);

		if (changed)
		{
			SurfaceMaterialDescription desc(staticFriction, kineticFriction, restitution, rollingResistance);
			desc.frictionCombine = frictionCombine;
			desc.restitutionCombine = restitutionCombine;
			desc.rollingCombine = rollingCombine;
			world.Update(materialHandle, desc);
		}
	}
}
