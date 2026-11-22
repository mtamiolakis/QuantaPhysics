#pragma once

#include <Quanta/Solver/Wide/SolverConstraintCollection.h>
#include <Quanta/Handles/SoftbodyHandle.h>

#include <cstdint>
#include <vector>

namespace Quanta
{
	// Keeps the solver's constraints up to date and assigns their colours.
	// No two constraints of a colour share a particle, so a colour can be solved in parallel.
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
			std::vector<uint64_t> particleColours;    // Per particle: one bit for each colour already using it
		};

		SolverConstraintCollection constraints;
		std::vector<SoftbodyRecord> softbodies;       // By softbody handle
	};
}