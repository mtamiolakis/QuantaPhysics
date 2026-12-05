#pragma once

#include <Quanta/Solver/Wide/SolverConstraintCollection.h>
#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>

#include <cstdint>
#include <type_traits>
#include <vector>

namespace Quanta
{
	// What a joint's colour is reserved on: the rigidbodies and particles it moves.
	// An invalid handle is a side that doesn't take part: the world, a static collider or a kinematic body.
	struct SolverConstraintNodes
	{
		RigidbodyHandle rigidA;
		RigidbodyHandle rigidB;
		SoftbodyHandle softA;
		SoftbodyHandle softB;
		int particleA = -1;
		int particleB = -1;

		bool operator==(const SolverConstraintNodes& other) const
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
		void UpdateTetrahedronVolumeConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle);
		void UpdateDihedralBendConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle);
		void UpdateSegmentBendConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle);
		void UpdateTetrahedronElasticityConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle);

		// Copies all of a body's constraint values into the solver
		void UpdateSoftbodyConstraints(const SoftbodyHandle handle, Softbody& body);

		// Adds a joint, with what its colour is reserved on.
		template <typename T>
		void AddJoint(const JointHandle handle, const T& joint, const SolverConstraintNodes& nodes)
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
		void UpdateJoint(const JointHandle handle, const T& joint, const SolverConstraintNodes& nodes)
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

		// ---- Rigid contacts ----

		// Adds a rigid contact, in the type for its point count. 'nodes' is what its colour is reserved on.
		template <typename T>
		void AddContact(const ContactConstraintHandle handle, const T& contact, const SolverConstraintNodes& nodes)
		{
			QT_ASSERT(!ContainsContact(handle), "The contact is already in the constraint graph");

			const size_t index = (size_t)(int)handle;
			if (index >= contactRecords.size())
				contactRecords.resize(index + 1);

			const uint32_t colour = AcquireColour(nodes);

			ContactRecord& record = contactRecords[index];
			record.nodes = nodes;
			record.type = ContactTypeIndex(contact);
			record.inGraph = true;

			VisitContactSet(record.type, [&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (std::is_same_v<typename Set::Traits::Source, T>)
						record.id = set.Add(colour, contact, handle);
				});
		}

		// Removes a rigid contact. Does nothing if it isn't in the graph.
		void RemoveContact(const ContactConstraintHandle handle)
		{
			if (!ContainsContact(handle))
				return;

			ContactRecord& record = contactRecords[(size_t)(int)handle];

			uint32_t colour = 0;
			VisitContactSet(record.type, [&](auto& set)
				{
					colour = set.GetLocation(record.id).colour;
					set.Remove(record.id);
				});

			ReleaseColour(colour, record.nodes);
			record.inGraph = false;
		}

		// Writes a contact's new values into its lane, if it has the same point count. Safe in parallel for different contacts.
		// False if the point count changed: the contact then needs MoveContact.
		template <typename T>
		bool TryUpdateContact(const ContactConstraintHandle handle, const T& contact)
		{
			const ContactRecord& record = contactRecords[(size_t)(int)handle];
			if (record.type != ContactTypeIndex(contact))
				return false;

			VisitContactSet(record.type, [&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (std::is_same_v<typename Set::Traits::Source, T>)
						set.Update(record.id, contact);
				});

			return true;
		}

		// Moves a contact whose point count changed to the type for its new count. It keeps its colour and its bodies.
		template <typename T>
		void MoveContact(const ContactConstraintHandle handle, const T& contact)
		{
			QT_ASSERT(ContainsContact(handle), "The contact isn't in the constraint graph");

			ContactRecord& record = contactRecords[(size_t)(int)handle];

			uint32_t colour = 0;
			RigidbodyState* bodyA = nullptr;
			RigidbodyState* bodyB = nullptr;

			VisitContactSet(record.type, [&](auto& set)
				{
					const SolverConstraintLocation location = set.GetLocation(record.id);
					const auto& bundle = set.GetBundle(location.colour, location.bundle);

					colour = location.colour;
					bodyA = bundle.bodiesA[location.lane];
					bodyB = bundle.bodiesB[location.lane];
					set.Remove(record.id);
				});

			record.type = ContactTypeIndex(contact);

			VisitContactSet(record.type, [&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (std::is_same_v<typename Set::Traits::Source, T>)
					{
						record.id = set.Add(colour, contact, handle);

						const SolverConstraintLocation location = set.GetLocation(record.id);
						auto& bundle = set.GetBundle(location.colour, location.bundle);
						bundle.bodiesA[location.lane] = bodyA;
						bundle.bodiesB[location.lane] = bodyB;
					}
				});
		}

		// Sets the bodies a contact's lane solves. The dummy body for a static side.
		void SetContactBodies(const ContactConstraintHandle handle, RigidbodyState* const bodyA, RigidbodyState* const bodyB)
		{
			const ContactRecord& record = contactRecords[(size_t)(int)handle];

			VisitContactSet(record.type, [&](auto& set)
				{
					const SolverConstraintLocation location = set.GetLocation(record.id);
					auto& bundle = set.GetBundle(location.colour, location.bundle);
					bundle.bodiesA[location.lane] = bodyA;
					bundle.bodiesB[location.lane] = bodyB;
				});
		}

		// A contact's moving bodies changed (a body became kinematic or dynamic): it takes a colour for the new ones.
		void SetContactNodes(const ContactConstraintHandle handle, const SolverConstraintNodes& nodes)
		{
			ContactRecord& record = contactRecords[(size_t)(int)handle];
			if (record.nodes == nodes)
				return;

			VisitContactSet(record.type, [&](auto& set)
				{
					const SolverConstraintLocation location = set.GetLocation(record.id);
					const auto contact = set.GetBundle(location.colour, location.bundle).GetLane((int)location.lane);

					set.Remove(record.id);
					ReleaseColour(location.colour, record.nodes);

					record.nodes = nodes;
					record.id = set.Add(AcquireColour(nodes), contact, handle);
				});
		}

		// Whether any of the contact's points pushed during the last step.
		bool WasContactSolved(const ContactConstraintHandle handle)
		{
			const ContactRecord& record = contactRecords[(size_t)(int)handle];

			bool solved = false;
			VisitContactSet(record.type, [&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					const SolverConstraintLocation& location = set.GetLocation(record.id);
					solved = Set::Traits::Solved(set.GetBundle(location.colour, location.bundle).data, (int)location.lane);
				});

			return solved;
		}

		// The contact in the graph, as its plain struct. T must be its type.
		template <typename T>
		T GetContact(const ContactConstraintHandle handle) const
		{
			QT_ASSERT(ContainsContact(handle), "The contact isn't in the constraint graph");

			const ContactRecord& record = contactRecords[(size_t)(int)handle];

			T contact = {};
			VisitContactSet(record.type, [&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (std::is_same_v<typename Set::Traits::Source, T>)
					{
						const SolverConstraintLocation& location = set.GetLocation(record.id);
						contact = set.GetBundle(location.colour, location.bundle).GetLane((int)location.lane);
					}
				});

			return contact;
		}

		bool ContainsContact(const ContactConstraintHandle handle) const
		{
			const int index = (int)handle;
			return index >= 0 && (size_t)index < contactRecords.size() && contactRecords[index].inGraph;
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
			std::vector<uint32_t> tetrahedronVolumeIds;          // Solver id, by volume constraint handle
			std::vector<uint32_t> dihedralBendIds;    // Solver id, by dihedral bend constraint handle
			std::vector<uint32_t> segmentBendIds;     // Solver id, by segment bend constraint handle
			std::vector<uint32_t> tetrahedronElasticityIds;   // Solver id, by tetrahedron elasticity constraint handle
			std::vector<uint64_t> particleColours;    // Per particle: one bit for each colour its constraints use
			std::vector<uint64_t> jointColours;       // Per particle: one bit for each colour its joints use. Kept while the body sleeps.
		};

		// A joint's place in the graph, by joint handle.
		struct JointRecord
		{
			uint32_t id = 0;              // Solver id
			SolverConstraintNodes nodes;       // What its colour is reserved on
			bool inGraph = false;
		};

		// The first colour free on all the nodes, marked as taken. Pairs use the low colours.
		// Joints with one node fill from the top, so they're solved last.
		uint32_t AcquireColour(const SolverConstraintNodes& nodes);

		// Frees a colour taken with AcquireColour.
		void ReleaseColour(const uint32_t colour, const SolverConstraintNodes& nodes);

		// Gets the joint colour masks of the nodes, each once. 'outUsed' also includes the particles' constraint colours.
		int GatherJointMasks(const SolverConstraintNodes& nodes, uint64_t** outMasks, uint64_t& outUsed);

		// A rigid contact's place in the graph, by contact handle.
		struct ContactRecord
		{
			uint32_t id = 0;              // Solver id, in the type set of 'type'
			SolverConstraintNodes nodes;  // What its colour is reserved on
			uint8_t type = 0;             // 0-3: convex with 1-4 points. 4-7: non-convex with 1-4 points
			bool inGraph = false;
		};

		static uint8_t ContactTypeIndex(const RigidRigidContactConstraint& contact) { return (uint8_t)(contact.pointCount - 1); }
		static uint8_t ContactTypeIndex(const RigidRigidNonConvexContactConstraint& contact) { return (uint8_t)(4 + contact.pointCount - 1); }

		// Calls f(set) with the type set of a contact type index.
		template <typename Self, typename F>
		static void VisitContactSetOf(Self& constraints, const uint8_t type, F&& f)
		{
			switch (type)
			{
			case 0: f(constraints.template GetTypeSet<RigidRigidContactConstraint1>()); break;
			case 1: f(constraints.template GetTypeSet<RigidRigidContactConstraint2>()); break;
			case 2: f(constraints.template GetTypeSet<RigidRigidContactConstraint3>()); break;
			case 3: f(constraints.template GetTypeSet<RigidRigidContactConstraint4>()); break;
			case 4: f(constraints.template GetTypeSet<RigidRigidNonConvexContactConstraint1>()); break;
			case 5: f(constraints.template GetTypeSet<RigidRigidNonConvexContactConstraint2>()); break;
			case 6: f(constraints.template GetTypeSet<RigidRigidNonConvexContactConstraint3>()); break;
			default: f(constraints.template GetTypeSet<RigidRigidNonConvexContactConstraint4>()); break;
			}
		}

		template <typename F> void VisitContactSet(const uint8_t type, F&& f) { VisitContactSetOf(constraints, type, f); }
		template <typename F> void VisitContactSet(const uint8_t type, F&& f) const { VisitContactSetOf(constraints, type, f); }

		SolverConstraintCollection constraints;
		std::vector<SoftbodyRecord> softbodies;       // By softbody handle
		std::vector<uint64_t> rigidColours;           // By rigidbody handle: one bit for each colour already using it
		std::vector<JointRecord> jointRecords;        // By joint handle
		std::vector<ContactRecord> contactRecords;    // By contact handle
	};
}