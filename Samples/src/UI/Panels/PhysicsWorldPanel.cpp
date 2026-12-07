#include "PhysicsWorldPanel.h"

#include <Application/ApplicationContext.h>
#include <Quanta.h>

#include <imgui.h>

#include <string>
#include <vector>

namespace QuantaRenderer::UI
{
	namespace
	{
		// Range of the fixed time step: 1 ms (1000 Hz) to 100 ms (10 Hz).
		constexpr float kMinFixedDtMs = 1.0f;
		constexpr float kMaxFixedDtMs = 100.0f;
	}

	void PhysicsWorldPanel::DrawContent(ApplicationContext& context)
	{
		Quanta::PhysicsWorld* world = context.physicsWorld;
		if (world == nullptr)
		{
			ImGui::Spacing();
			ImGui::TextDisabled("The current demo has no physics world.");
			return;
		}

		Quanta::PhysicsWorldOptions options = world->GetWorldOptions();
		bool optionsChanged = false;

		ImGui::SeparatorText("World Stats");

		ImGui::TextDisabled("Bodies Total: %d", world->GetBodyCount());
		ImGui::TextDisabled("Rigidbodies: %d", world->GetRigidbodyCount());
		ImGui::TextDisabled("Softbodies: %d", world->GetSoftbodyCount());
		ImGui::TextDisabled("Joints: %d", world->GetJointCount());
		const Quanta::ContactPairCacheStats& s = world->GetContactCacheStats();
		ImGui::TextDisabled("Contacts: %d (updated %d, added %d, removed %d, reused %d)", s.contacts, s.updatedContacts, s.addedContacts, s.removedContacts, s.reusedContacts);
		ImGui::TextDisabled("Anchors carried: %d / %d points", s.carriedAnchors, s.updatedPoints);
		if (options.enableSleeping)
		{
			ImGui::TextDisabled("Islands: %d", world->GetSleepingIslandCount());
			ImGui::TextDisabled("Sleeping bodies: %d", world->GetSleepingBodyCount());
		}
		ImGui::TextDisabled("Constraint Sets: %d", world->GetSolverColourStats().colours);
		ImGui::TextDisabled("Largest Constraint Set: %zu", world->GetSolverColourStats().largestColour);
		ImGui::TextDisabled("Serial Constraint Set Size: %zu", world->GetSolverColourStats().serialItems);
		ImGui::TextDisabled("Worker Threads: %d", world->GetConfiguration().workerCount);

		ImGui::SeparatorText("Time step");

		float fixedDtMs = 1000.0f * context.fixedDt;
		if (ImGui::SliderFloat("Fixed time step", &fixedDtMs, kMinFixedDtMs, kMaxFixedDtMs, "%.2f ms", ImGuiSliderFlags_AlwaysClamp))
			context.fixedDt = 0.001f * fixedDtMs;
		ImGui::SetItemTooltip("Simulated time per FixedUpdate. Smaller steps are more accurate and cost more per second.");

		ImGui::TextDisabled("%.1f steps per second", 1.0f / context.fixedDt);

		optionsChanged |= ImGui::SliderInt("Substeps", &options.solverSubsteps, 1, 64, "%d", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Solver substeps per fixed step. More substeps make stiffer, more stable contacts and constraints.");

		ImGui::TextDisabled("Substep: %.3f ms", 1000.0f * context.fixedDt / options.solverSubsteps);

		optionsChanged |= ImGui::Checkbox("Solve Distance Constraints", &options.solveDistanceConstraints);
		optionsChanged |= ImGui::Checkbox("Solve Tetrahedron Volume Constraints", &options.solveTetrahedronVolumeConstraints);
		optionsChanged |= ImGui::Checkbox("Solve Dihedral Bend Constraints", &options.solveDihedralBendConstraints);
		optionsChanged |= ImGui::Checkbox("Solve Segment Bend Constraints", &options.solveSegmentBendConstraints);
		optionsChanged |= ImGui::Checkbox("Solve Tetrahedron Elasticity Constraints", &options.solveTetrahedronElasticityConstraints);

		ImGui::SeparatorText("Forces");

		optionsChanged |= ImGui::DragFloat3("Gravity", &options.gravity.x, 0.05f, -100.0f, 100.0f, "%.2f");

		ImGui::SeparatorText("Limits");

		optionsChanged |= ImGui::DragFloat("Max velocity", &options.maxLinearVelocity, 0.1f, 0.0f, 1000.0f, "%.1f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Rigidbody velocities above this are clamped.");
		optionsChanged |= ImGui::DragFloat("Max angular velocity", &options.maxAngularVelocity, 0.1f, 0.0f, 1000.0f, "%.1f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Rigidbody angular velocities above this are clamped.");
		optionsChanged |= ImGui::DragFloat("Max particle velocity", &options.maxParticleVelocity, 0.1f, 0.0f, 1000.0f, "%.1f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Softbody particle velocities above this are clamped.");
		optionsChanged |= ImGui::DragFloat("Restitution Threshold", &options.restitutionThreshold, 0.01f, 0.1f, 10.0f, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Contacts with relative velocity below this will not bounce. Should not be set below 2 * |gravity| * substepTime, so resting contacts don't jitter.");
		optionsChanged |= ImGui::DragFloat("Max Depenetration Velocity", &options.maxDepenetrationVelocity, 0.01f, 0.1f, 20.0f, "%.2f m/s", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("The max velocity objects gain while resolving collisions.");


		ImGui::SeparatorText("Sleeping");
		optionsChanged |= ImGui::Checkbox("Enable sleeping", &options.enableSleeping);

		ImGui::SeparatorText("Collisions");
		if (ImGui::DragFloat("Broad phase margin", &options.broadPhaseMargin, 0.001f, 0.0f, 0.5f, "%.3f m", ImGuiSliderFlags_AlwaysClamp))
		{
			optionsChanged = true;
			options.speculativeDistance = std::min(options.broadPhaseMargin, options.speculativeDistance);
			options.softSpeculativeDistance = std::min(options.broadPhaseMargin, options.softSpeculativeDistance);
		}
		ImGui::SetItemTooltip("Grows every collider's bounds: pairs are found a little before they touch.");

		optionsChanged |= ImGui::DragFloat("Speculative distance", &options.speculativeDistance, 0.0005f, 0.0f, options.broadPhaseMargin, "%.4f m", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Contacts are made this far before shapes touch. Larger: steadier stacks, more contacts.");

		optionsChanged |= ImGui::DragFloat("Soft speculative distance", &options.softSpeculativeDistance, 0.0005f, 0.0f, options.broadPhaseMargin, "%.4f m", ImGuiSliderFlags_AlwaysClamp);
		ImGui::SetItemTooltip("Softbody contacts are made this far before shapes touch.");

		optionsChanged |= ImGui::DragFloat("Contact Reuse Distance", &options.contactReuseDistance, 0.00005f, 0.0f, options.speculativeDistance, "%.4f m", ImGuiSliderFlags_AlwaysClamp);
		float angle = Quanta::Math::kRadToDeg * options.contactReuseAngle;
		optionsChanged |= ImGui::DragFloat("Contact Reuse Angle", &angle, 0.05f, 0.0f, 10.0f, "%.4f m", ImGuiSliderFlags_AlwaysClamp);
		options.contactReuseAngle = angle * Quanta::Math::kDegToRad;

		if (ImGui::TreeNode("Layer collision matrix"))
		{
			optionsChanged |= DrawCollisionMatrix(options.collisionMatrix, context);
			ImGui::TreePop();
		}

		ImGui::SeparatorText("Additional settings");
		optionsChanged |= ImGui::Checkbox("Use gyroscopic term", &options.useGyroscopicTerm);

		ImGui::Spacing();
		if (ImGui::Button("Reset to engine defaults"))
		{
			options = Quanta::PhysicsWorldOptions::Default();
			optionsChanged = true;
		}
		ImGui::SetItemTooltip("Resets the world options above, including the collision matrix. The fixed time step is kept.");

		if (optionsChanged)
		{
			world->SetWorldOptions(options);
		}
	}

	bool PhysicsWorldPanel::DrawCollisionMatrix(Quanta::CollisionMatrix& matrix, const ApplicationContext& context)
	{
		bool matrixChanged = false;

		ImGui::Checkbox("Show All layers", &showAllLayers);

		ImGui::SameLine();
		if (ImGui::SmallButton("Enable all"))
		{
			for (uint32_t& mask : matrix.masks) mask = 0xFFFFFFFFu;
			matrixChanged = true;
		}

		ImGui::SameLine();
		if (ImGui::SmallButton("Disable all"))
		{
			for (uint32_t& mask : matrix.masks) mask = 0u;
			matrixChanged = true;
		}

		// The layers to show, and their labels.
		std::vector<int> layers;
		std::vector<std::string> labels;
		if (showAllLayers)
		{
			for (int i = 0; i < 32; i++)
			{
				layers.push_back(i);
				labels.push_back("Layer " + std::to_string(i));
			}
		}

		const int count = (int)layers.size();
		if (count == 0)
			return false;

		// Not NoHostExtendX: the angled column names lean to the right past the last column,
		// and a table only as wide as its columns would clip them.
		const ImGuiTableFlags flags =
			ImGuiTableFlags_SizingFixedFit |
			ImGuiTableFlags_BordersInnerV |
			ImGuiTableFlags_HighlightHoveredColumn;

		// Steeper column headers (ImGui allows up to 50 degrees).
		ImGui::PushStyleVar(ImGuiStyleVar_TableAngledHeadersAngle, 50.0f * (3.14159265f / 180.0f));

		if (ImGui::BeginTable("CollisionMatrix", count + 1, flags))
		{
			ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
			for (int c = 0; c < count; c++)
				ImGui::TableSetupColumn(labels[count - 1 - c].c_str(), ImGuiTableColumnFlags_AngledHeader | ImGuiTableColumnFlags_WidthFixed);

			ImGui::TableAngledHeadersRow();

			// Row r shows the layers from its own one to the last: the pairs below the
			// diagonal are the same pairs again, so they're left out and the matrix is a triangle.
			for (int r = 0; r < count; r++)
			{
				const int a = layers[r];

				ImGui::TableNextRow();
				ImGui::TableSetColumnIndex(0);
				ImGui::AlignTextToFramePadding();
				ImGui::TextUnformatted(labels[r].c_str());

				for (int c = 0; c < count - r; c++)
				{
					const int b = layers[count - 1 - c];

					ImGui::TableSetColumnIndex(c + 1);
					ImGui::PushID(a * 32 + b);

					bool collide = matrix.ShouldCollide(a, b);
					if (ImGui::Checkbox("##collide", &collide))
					{
						matrix.Set(a, b, collide);   // sets both directions
						matrixChanged = true;
					}

					ImGui::SetItemTooltip("%s / %s", labels[r].c_str(), labels[count - 1 - c].c_str());
					ImGui::PopID();
				}
			}

			ImGui::EndTable();
		}

		ImGui::PopStyleVar();

		return matrixChanged;
	}
}
