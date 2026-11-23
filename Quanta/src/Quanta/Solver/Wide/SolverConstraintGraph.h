#pragma once

#include <Quanta/Solver/Wide/SolverConstraintCollection.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	// What a joint's colour is reserved on: the rigidbodies and particles it moves.
	// An invalid handle is a side that doesn't take part: the world, a static collider or a kinematic body.
	struct SolverJointNodes
	{
		RigidbodyHandle rigidA;
		RigidbodyHandle rigidB;
		SoftbodyHandle softA;
		SoftbodyHandle softB;
		int particleA = -1;
		int particleB = -1;

		bool operator==(const SolverJointNodes& other) const
		{
			return rigidA == other.rigidA && rigidB == other.rigidB && softA == other.softA && softB == other.softB
				&& particleA == other.particleA && particleB == other.particleB;
		}
	};

	// Keeps the solver's constraints up to date and assigns their colours.
	// No two constraints of a colour share a particle or a moving rigidbody, so a colour can be solved in parallel.
	// Only awake bodies are in the graph: sleeping removes a body, waking adds it back.
	class SolverConstraintGraph
	{
	public:
		SolverConstraintGraph() = default;
		SolverConstraintGraph(const SolverConstraintGraph&) = delete;
		SolverConstraintGraph& operator=(const SolverConstraintGraph&) = delete;

		// Adds all of a body's constraints. The body's particle array must not reallocate while it's in the graph.
		void AddSoftbody(const SoftbodyHandle handle, Softbody& body);

		// Removes all of a body's constraints.
		void RemoveSoftbody(const SoftbodyHandle handle);

		bool ContainsSoftbody(const SoftbodyHandle handle) const;

		// Copies one constraint's current values into the solver. Does nothing if the body isn't in the graph.
		void UpdateDistanceConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle);
		void UpdateVolumeConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle);

		// Copies all of a body's constraint values into the solver
		void UpdateSoftbodyConstraints(const SoftbodyHandle handle, Softbody& body);

		// Adds a joint, with what its colour is reserved on.
		template <typename T>
		void AddJoint(const JointHandle handle, const T& joint, const SolverJointNodes& nodes)
		{
			QT_ASSERT(!ContainsJoint(handle), "The joint is already in the constraint graph");

			const size_t index = (size_t)(int)handle;
			if (index >= jointRecords.size())
				jointRecords.resize(index + 1);

			const uint32_t colour = AcquireColour(nodes);
			jointRecords[index] = { constraints.GetTypeSet<T>().Add(colour, joint, handle), nodes, true };
		}

		// Removes a joint. Does nothing if it isn't in the graph.
		template <typename T>
		void RemoveJoint(const JointHandle handle)
		{
			if (!ContainsJoint(handle))
				return;

			JointRecord& record = jointRecords[(size_t)(int)handle];
			auto& set = constraints.GetTypeSet<T>();

			const uint32_t colour = set.GetLocation(record.id).colour;
			set.Remove(record.id);
			ReleaseColour(colour, record.nodes);
			record.inGraph = false;
		}

		// Copies a joint's current values into the solver. It changes colour only if what it moves changed.
		template <typename T>
		void UpdateJoint(const JointHandle handle, const T& joint, const SolverJointNodes& nodes)
		{
			if (!ContainsJoint(handle))
				return;

			const JointRecord& record = jointRecords[(size_t)(int)handle];
			if (record.nodes == nodes)
			{
				constraints.GetTypeSet<T>().Update(record.id, joint);
				return;
			}

			RemoveJoint<T>(handle);
			AddJoint<T>(handle, joint, nodes);
		}

		// Gets what a joint applied in the last step, as summed lambdas. False if not found
		template <typename T>
		bool GetJointReaction(const JointHandle handle, Math::Vector3& outLinear, Math::Vector3& outAngular) const
		{
			if (!ContainsJoint(handle))
				return false;

			const auto& set = constraints.GetTypeSet<T>();
			const SolverConstraintLocation& location = set.GetLocation(jointRecords[(size_t)(int)handle].id);
			const auto& reactions = set.GetBundle(location.colour, location.bundle).reactions;

			outLinear = reactions.linear.Get((int)location.lane);
			outAngular = reactions.angular.Get((int)location.lane);
			return true;
		}

		bool ContainsJoint(const JointHandle handle) const
		{
			const int index = (int)handle;
			return index >= 0 && (size_t)index < jointRecords.size() && jointRecords[index].inGraph;
		}

		void Clear();

		SolverConstraintCollection& GetConstraints() { return constraints; }
		const SolverConstraintCollection& GetConstraints() const { return constraints; }

	private:
		// A body's place in the graph, by softbody handle.
		struct SoftbodyRecord
		{
			bool inGraph = false;
			std::vector<uint32_t> distanceIds;        // Solver id, by distance constraint handle
			std::vector<uint32_t> volumeIds;          // Solver id, by volume constraint handle
			std::vector<uint64_t> particleColours;    // Per particle: one bit for each colour its constraints use
			std::vector<uint64_t> jointColours;       // Per particle: one bit for each colour its joints use. Kept while the body sleeps.
		};

		// A joint's place in the graph, by joint handle.
		struct JointRecord
		{
			uint32_t id = 0;              // Solver id
			SolverJointNodes nodes;       // What its colour is reserved on
			bool inGraph = false;
		};

		// The first colour free on all the nodes, marked as taken. Pairs use the low colours.
		// Joints with one node fill from the top, so they're solved last.
		uint32_t AcquireColour(const SolverJointNodes& nodes);

		// Frees a colour taken with AcquireColour.
		void ReleaseColour(const uint32_t colour, const SolverJointNodes& nodes);

		// Gets the joint colour masks of the nodes, each once. 'outUsed' also includes the particles' constraint colours.
		int GatherJointMasks(const SolverJointNodes& nodes, uint64_t** outMasks, uint64_t& outUsed);

		SolverConstraintCollection constraints;
		std::vector<SoftbodyRecord> softbodies;       // By softbody handle
		std::vector<uint64_t> rigidColours;           // By rigidbody handle: one bit for each colour already using it
		std::vector<JointRecord> jointRecords;        // By joint handle
	};
}