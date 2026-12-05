#include "qtpch.h"
#include "SolverConstraintGraph.h"

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Softbodies/Softbody.h>

#include <algorithm>
#include <type_traits>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace Quanta
{
	// Bundles hold pointers into each body's particle array: moving a Softbody must keep that array where it is.
	static_assert(std::is_nothrow_move_constructible_v<Softbody>&& std::is_nothrow_move_assignable_v<Softbody>,
		"Softbody must move its arrays, never copy them");

	namespace
	{
		constexpr uint64_t kPairColours = (1ull << 60) - 1ull;   // Colours 0..59
		constexpr uint64_t kSingleColours = ~1ull;               // Colours 1..63

		int LowestBit(const uint64_t value)
		{
#if defined(_MSC_VER)
			unsigned long index;
			_BitScanForward64(&index, value);
			return (int)index;
#else
			return __builtin_ctzll(value);
#endif
		}

		int HighestBit(const uint64_t value)
		{
#if defined(_MSC_VER)
			unsigned long index;
			_BitScanReverse64(&index, value);
			return (int)index;
#else
			return 63 - __builtin_clzll(value);
#endif
		}

		void GetParticleIndices(const DistanceConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
		}

		void GetParticleIndices(const TetrahedronVolumeConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
			indices[2] = constraint.c;
			indices[3] = constraint.d;
		}

		void GetParticleIndices(const DihedralBendConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
			indices[2] = constraint.c;
			indices[3] = constraint.d;
		}

		void GetParticleIndices(const SegmentBendConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
			indices[2] = constraint.c;
		}

		void GetParticleIndices(const TetrahedronElasticityConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
			indices[2] = constraint.c;
			indices[3] = constraint.d;
		}

		// The lowest colour free on all of the constraint's particles, or the serial bucket if none is.
		template <int N>
		uint32_t PickColour(const std::vector<uint64_t>& particleColours, const std::vector<uint64_t>& jointColours, const uint32_t* indices)
		{
			uint64_t used = 0;
			for (int k = 0; k < N; k++)
				used |= particleColours[indices[k]] | jointColours[indices[k]];

			return used == ~0ull ? SolverColours::kSerial : (uint32_t)LowestBit(~used);
		}

		template <typename T>
		void AddConstraints(SolverConstraintTypeSet<T, Simd::kWidth>& set, const std::vector<T>& source, const std::vector<uint32_t>& handleToIndex,
			Particle* particles, const Math::Vector3* previousPositions, std::vector<uint64_t>& particleColours, const std::vector<uint64_t>& jointColours, std::vector<uint32_t>& ids)
		{
			constexpr int N = SolverConstraintTraits<T>::kParticles;

			ids.resize(handleToIndex.size());
			for (size_t handle = 0; handle < handleToIndex.size(); handle++)
			{
				const T& constraint = source[handleToIndex[handle]];

				uint32_t indices[N];
				GetParticleIndices(constraint, indices);

				const uint32_t colour = PickColour<N>(particleColours, jointColours, indices);

				// The serial bucket runs on one thread, so it doesn't reserve anything.
				if (colour != SolverColours::kSerial)
				{
					const uint64_t bit = 1ull << colour;
					for (int k = 0; k < N; k++)
						particleColours[indices[k]] |= bit;
				}

				Particle* lanes[N];
				const Math::Vector3* previous[N];
				for (int k = 0; k < N; k++)
				{
					lanes[k] = &particles[indices[k]];
					previous[k] = &previousPositions[indices[k]];
				}

				ids[handle] = set.Add(colour, lanes, constraint, previous);
			}
		}

		template <typename T>
		void UpdateConstraint(SolverConstraintTypeSet<T, Simd::kWidth>& set, const std::vector<T>& source, const std::vector<uint32_t>& handleToIndex,
			Particle* particles, const Math::Vector3* previousPositions, const std::vector<uint32_t>& ids, const size_t handle)
		{
			constexpr int N = SolverConstraintTraits<T>::kParticles;

			const T& constraint = source[handleToIndex[handle]];

			uint32_t indices[N];
			GetParticleIndices(constraint, indices);

			Particle* lanes[N];
			const Math::Vector3* previous[N];
			for (int k = 0; k < N; k++)
			{
				lanes[k] = &particles[indices[k]];
				previous[k] = &previousPositions[indices[k]];
			}

			set.Update(ids[handle], lanes, constraint, previous);
		}
	}

	void SolverConstraintGraph::AddSoftbody(const SoftbodyHandle handle, Softbody& body)
	{
		QT_ASSERT(handle.IsValid(), "Adding an invalid softbody to the constraint graph");
		QT_ASSERT(!ContainsSoftbody(handle), "The softbody is already in the constraint graph");

		const size_t index = (size_t)(int)handle;
		if (index >= softbodies.size())
			softbodies.resize(index + 1);

		SoftbodyRecord& record = softbodies[index];
		record.inGraph = true;
		record.particleColours.assign(body.particles.size(), 0ull);
		record.jointColours.resize(body.particles.size(), 0ull);

		AddConstraints(constraints.GetTypeSet<DistanceConstraint>(), body.distanceConstraints, body.distanceConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.particleColours, record.jointColours, record.distanceIds);

		AddConstraints(constraints.GetTypeSet<TetrahedronVolumeConstraint>(), body.tetrahedronVolumeConstraints, body.tetrahedronVolumeConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.particleColours, record.jointColours, record.tetrahedronVolumeIds);

		AddConstraints(constraints.GetTypeSet<DihedralBendConstraint>(), body.dihedralConstraints, body.dihedralConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.particleColours, record.jointColours, record.dihedralBendIds);

		AddConstraints(constraints.GetTypeSet<SegmentBendConstraint>(), body.segmentBendConstraints, body.segmentBendConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.particleColours, record.jointColours, record.segmentBendIds);

		AddConstraints(constraints.GetTypeSet<TetrahedronElasticityConstraint>(), body.tetrahedronElasticityConstraints, body.tetrahedronElasticityConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.particleColours, record.jointColours, record.tetrahedronElasticityIds);
	}

	void SolverConstraintGraph::RemoveSoftbody(const SoftbodyHandle handle)
	{
		// A sleeping body isn't in the graph: nothing to do.
		if (!ContainsSoftbody(handle))
			return;

		SoftbodyRecord& record = softbodies[(size_t)(int)handle];

		auto& distances = constraints.GetTypeSet<DistanceConstraint>();
		for (size_t i = record.distanceIds.size(); i > 0; i--)
			distances.Remove(record.distanceIds[i - 1]);

		auto& volumes = constraints.GetTypeSet<TetrahedronVolumeConstraint>();
		for (size_t i = record.tetrahedronVolumeIds.size(); i > 0; i--)
			volumes.Remove(record.tetrahedronVolumeIds[i - 1]);

		auto& bends = constraints.GetTypeSet<DihedralBendConstraint>();
		for (size_t i = record.dihedralBendIds.size(); i > 0; i--)
			bends.Remove(record.dihedralBendIds[i - 1]);

		auto& segmentBends = constraints.GetTypeSet<SegmentBendConstraint>();
		for (size_t i = record.segmentBendIds.size(); i > 0; i--)
			segmentBends.Remove(record.segmentBendIds[i - 1]);

		auto& elasticities = constraints.GetTypeSet<TetrahedronElasticityConstraint>();
		for (size_t i = record.tetrahedronElasticityIds.size(); i > 0; i--)
			elasticities.Remove(record.tetrahedronElasticityIds[i - 1]);

		record.inGraph = false;
		record.distanceIds.clear();
		record.tetrahedronVolumeIds.clear();
		record.dihedralBendIds.clear();
		record.tetrahedronElasticityIds.clear();
		record.segmentBendIds.clear();
		record.particleColours.clear();
	}

	bool SolverConstraintGraph::ContainsSoftbody(const SoftbodyHandle handle) const
	{
		const int index = (int)handle;
		return index >= 0 && (size_t)index < softbodies.size() && softbodies[index].inGraph;
	}

	void SolverConstraintGraph::UpdateDistanceConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];
		QT_ASSERT(constraintHandle >= 0 && (size_t)constraintHandle < record.distanceIds.size(), "Distance constraint handle out of range");

		UpdateConstraint(constraints.GetTypeSet<DistanceConstraint>(), body.distanceConstraints, body.distanceConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.distanceIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateTetrahedronVolumeConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];
		QT_ASSERT(constraintHandle >= 0 && (size_t)constraintHandle < record.tetrahedronVolumeIds.size(), "Tetrahedron volume constraint handle out of range");

		UpdateConstraint(constraints.GetTypeSet<TetrahedronVolumeConstraint>(), body.tetrahedronVolumeConstraints, body.tetrahedronVolumeConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.tetrahedronVolumeIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateDihedralBendConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];
		QT_ASSERT(constraintHandle >= 0 && (size_t)constraintHandle < record.dihedralBendIds.size(), "Dihedral bend constraint handle out of range");

		UpdateConstraint(constraints.GetTypeSet<DihedralBendConstraint>(), body.dihedralConstraints, body.dihedralConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.dihedralBendIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateSegmentBendConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];
		QT_ASSERT(constraintHandle >= 0 && (size_t)constraintHandle < record.segmentBendIds.size(), "Segment bend constraint handle out of range");

		UpdateConstraint(constraints.GetTypeSet<SegmentBendConstraint>(), body.segmentBendConstraints, body.segmentBendConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.segmentBendIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateTetrahedronElasticityConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];
		QT_ASSERT(constraintHandle >= 0 && (size_t)constraintHandle < record.tetrahedronElasticityIds.size(), "Tetrahedron elasticity constraint handle out of range");

		UpdateConstraint(constraints.GetTypeSet<TetrahedronElasticityConstraint>(), body.tetrahedronElasticityConstraints, body.tetrahedronElasticityConstraintHandleToIndex,
			body.particles.data(), body.prevPos.data(), record.tetrahedronElasticityIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateSoftbodyConstraints(const SoftbodyHandle handle, Softbody& body)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];

		for (size_t i = 0; i < record.distanceIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<DistanceConstraint>(), body.distanceConstraints, body.distanceConstraintHandleToIndex,
				body.particles.data(), body.prevPos.data(), record.distanceIds, i);

		for (size_t i = 0; i < record.tetrahedronVolumeIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<TetrahedronVolumeConstraint>(), body.tetrahedronVolumeConstraints, body.tetrahedronVolumeConstraintHandleToIndex,
				body.particles.data(), body.prevPos.data(), record.tetrahedronVolumeIds, i);

		for (size_t i = 0; i < record.dihedralBendIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<DihedralBendConstraint>(), body.dihedralConstraints, body.dihedralConstraintHandleToIndex,
				body.particles.data(), body.prevPos.data(), record.dihedralBendIds, i);

		for (size_t i = 0; i < record.segmentBendIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<SegmentBendConstraint>(), body.segmentBendConstraints, body.segmentBendConstraintHandleToIndex,
				body.particles.data(), body.prevPos.data(), record.segmentBendIds, i);

		for (size_t i = 0; i < record.tetrahedronElasticityIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<TetrahedronElasticityConstraint>(), body.tetrahedronElasticityConstraints, body.tetrahedronElasticityConstraintHandleToIndex,
				body.particles.data(), body.prevPos.data(), record.tetrahedronElasticityIds, i);
	}

	int SolverConstraintGraph::GatherJointMasks(const SolverConstraintNodes& nodes, uint64_t** outMasks, uint64_t& outUsed)
	{
		const size_t rigidCount = (size_t)(std::max((int)nodes.rigidA, (int)nodes.rigidB) + 1);
		if (rigidCount > rigidColours.size())
			rigidColours.resize(rigidCount, 0ull);

		const size_t softCount = (size_t)(std::max((int)nodes.softA, (int)nodes.softB) + 1);
		if (softCount > softbodies.size())
			softbodies.resize(softCount);

		int count = 0;
		outUsed = 0;

		auto addRigid = [&](const RigidbodyHandle body)
			{
				outMasks[count] = &rigidColours[(int)body];
				outUsed |= *outMasks[count++];
			};

		auto addParticle = [&](const SoftbodyHandle body, const int particle)
			{
				SoftbodyRecord& record = softbodies[(int)body];
				if ((size_t)particle >= record.jointColours.size())
					record.jointColours.resize((size_t)particle + 1, 0ull);

				if ((size_t)particle < record.particleColours.size())
					outUsed |= record.particleColours[particle];

				outMasks[count] = &record.jointColours[particle];
				outUsed |= *outMasks[count++];
			};

		if (nodes.rigidA.IsValid())
			addRigid(nodes.rigidA);
		if (nodes.rigidB.IsValid() && nodes.rigidB != nodes.rigidA)
			addRigid(nodes.rigidB);

		if (nodes.softA.IsValid())
			addParticle(nodes.softA, nodes.particleA);
		if (nodes.softB.IsValid() && (nodes.softB != nodes.softA || nodes.particleB != nodes.particleA))
			addParticle(nodes.softB, nodes.particleB);

		return count;
	}

	uint32_t SolverConstraintGraph::AcquireColour(const SolverConstraintNodes& nodes)
	{
		uint64_t* masks[4];
		uint64_t used = 0;
		const int count = GatherJointMasks(nodes, masks, used);

		if (count == 0)
			return SolverColours::kSerial;   // Nothing moves: the colour doesn't matter

		const uint64_t free = ~used & (count > 1 ? kPairColours : kSingleColours);
		if (free == 0)
			return SolverColours::kSerial;

		const int colour = count > 1 ? LowestBit(free) : HighestBit(free);
		for (int i = 0; i < count; i++)
			*masks[i] |= 1ull << colour;

		return (uint32_t)colour;
	}

	void SolverConstraintGraph::ReleaseColour(const uint32_t colour, const SolverConstraintNodes& nodes)
	{
		// The serial bucket doesn't reserve anything.
		if (colour == SolverColours::kSerial)
			return;

		uint64_t* masks[4];
		uint64_t used = 0;
		const int count = GatherJointMasks(nodes, masks, used);

		const uint64_t bit = 1ull << colour;
		for (int i = 0; i < count; i++)
		{
			QT_ASSERT((*masks[i] & bit) != 0, "Releasing a colour the joint doesn't use");
			*masks[i] &= ~bit;
		}
	}

	void SolverConstraintGraph::Clear()
	{
		constraints.Clear();
		softbodies.clear();
		rigidColours.clear();
		jointRecords.clear();
		contactRecords.clear();
	}
}