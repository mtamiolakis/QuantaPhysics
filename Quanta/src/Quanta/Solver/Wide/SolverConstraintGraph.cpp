#include "qtpch.h"
#include "SolverConstraintGraph.h"

#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Softbodies/Softbody.h>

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

		void GetParticleIndices(const DistanceConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
		}

		void GetParticleIndices(const VolumeConstraint& constraint, uint32_t* indices)
		{
			indices[0] = constraint.a;
			indices[1] = constraint.b;
			indices[2] = constraint.c;
			indices[3] = constraint.d;
		}

		// The lowest colour free on all of the constraint's particles, or the serial bucket if none is.
		template <int N>
		uint32_t PickColour(const std::vector<uint64_t>& particleColours, const uint32_t* indices)
		{
			uint64_t used = 0;
			for (int k = 0; k < N; k++)
				used |= particleColours[indices[k]];

			return used == ~0ull ? SolverColours::kSerial : (uint32_t)LowestBit(~used);
		}

		template <typename T>
		void AddConstraints(SolverConstraintTypeSet<T, Simd::kWidth>& set, const std::vector<T>& source, const std::vector<uint32_t>& handleToIndex,
			Particle* particles, std::vector<uint64_t>& particleColours, std::vector<uint32_t>& ids)
		{
			constexpr int N = SolverConstraintTraits<T>::kParticles;

			ids.resize(handleToIndex.size());
			for (size_t handle = 0; handle < handleToIndex.size(); handle++)
			{
				const T& constraint = source[handleToIndex[handle]];

				uint32_t indices[N];
				GetParticleIndices(constraint, indices);

				const uint32_t colour = PickColour<N>(particleColours, indices);

				// The serial bucket runs on one thread, so it doesn't reserve anything.
				if (colour != SolverColours::kSerial)
				{
					const uint64_t bit = 1ull << colour;
					for (int k = 0; k < N; k++)
						particleColours[indices[k]] |= bit;
				}

				Particle* lanes[N];
				for (int k = 0; k < N; k++)
					lanes[k] = &particles[indices[k]];

				ids[handle] = set.Add(colour, lanes, constraint);
			}
		}

		template <typename T>
		void UpdateConstraint(SolverConstraintTypeSet<T, Simd::kWidth>& set, const std::vector<T>& source, const std::vector<uint32_t>& handleToIndex,
			Particle* particles, const std::vector<uint32_t>& ids, const size_t handle)
		{
			constexpr int N = SolverConstraintTraits<T>::kParticles;

			const T& constraint = source[handleToIndex[handle]];

			uint32_t indices[N];
			GetParticleIndices(constraint, indices);

			Particle* lanes[N];
			for (int k = 0; k < N; k++)
				lanes[k] = &particles[indices[k]];

			set.Update(ids[handle], lanes, constraint);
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

		AddConstraints(constraints.GetTypeSet<DistanceConstraint>(), body.distanceConstraints, body.distanceConstraintHandleToIndex,
			body.particles.data(), record.particleColours, record.distanceIds);

		AddConstraints(constraints.GetTypeSet<VolumeConstraint>(), body.volumeConstraints, body.volumeConstraintHandleToIndex,
			body.particles.data(), record.particleColours, record.volumeIds);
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

		auto& volumes = constraints.GetTypeSet<VolumeConstraint>();
		for (size_t i = record.volumeIds.size(); i > 0; i--)
			volumes.Remove(record.volumeIds[i - 1]);

		record.inGraph = false;
		record.distanceIds.clear();
		record.volumeIds.clear();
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
			body.particles.data(), record.distanceIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateVolumeConstraint(const SoftbodyHandle handle, Softbody& body, const int constraintHandle)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];
		QT_ASSERT(constraintHandle >= 0 && (size_t)constraintHandle < record.volumeIds.size(), "Volume constraint handle out of range");

		UpdateConstraint(constraints.GetTypeSet<VolumeConstraint>(), body.volumeConstraints, body.volumeConstraintHandleToIndex,
			body.particles.data(), record.volumeIds, (size_t)constraintHandle);
	}

	void SolverConstraintGraph::UpdateSoftbodyConstraints(const SoftbodyHandle handle, Softbody& body)
	{
		if (!ContainsSoftbody(handle))
			return;

		const SoftbodyRecord& record = softbodies[(size_t)(int)handle];

		for (size_t i = 0; i < record.distanceIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<DistanceConstraint>(), body.distanceConstraints, body.distanceConstraintHandleToIndex,
				body.particles.data(), record.distanceIds, i);

		for (size_t i = 0; i < record.volumeIds.size(); i++)
			UpdateConstraint(constraints.GetTypeSet<VolumeConstraint>(), body.volumeConstraints, body.volumeConstraintHandleToIndex,
				body.particles.data(), record.volumeIds, i);
	}

	void SolverConstraintGraph::Clear()
	{
		constraints.Clear();
		softbodies.clear();
	}
}