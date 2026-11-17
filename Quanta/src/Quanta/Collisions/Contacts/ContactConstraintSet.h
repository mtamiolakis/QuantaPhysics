#pragma once

#include <tuple>

#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraintTypeSet.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>

namespace Quanta
{
	// A set of contact constraints.
	struct ContactConstraintSet
	{
		std::tuple<
			ContactConstraintTypeSet<RigidRigidContactConstraint>,
			ContactConstraintTypeSet<RigidRigidNonConvexContactConstraint>,
			ContactConstraintTypeSet<RigidParticleContactConstraint>,
			ContactConstraintTypeSet<RigidSegmentContactConstraint>,
			ContactConstraintTypeSet<RigidTriangleContactConstraint>,
			ContactConstraintTypeSet<ParticleParticleContactConstraint>,
			ContactConstraintTypeSet<ParticleSegmentContactConstraint>,
			ContactConstraintTypeSet<ParticleTriangleContactConstraint>,
			ContactConstraintTypeSet<SegmentSegmentContactConstraint>
		> typeSets;

		template <typename T>
		ContactConstraintTypeSet<T>& GetTypeSet()
		{
			return std::get<ContactConstraintTypeSet<T>>(typeSets);
		}

		template <typename T>
		const ContactConstraintTypeSet<T>& GetTypeSet() const
		{
			return std::get<ContactConstraintTypeSet<T>>(typeSets);
		}

		/// <summary>
		/// Gets the total number of constraints in this set.
		/// </summary>
		/// <returns>The number of constraints.</returns>
		int Size() const
		{
			int size = 0;
			std::apply([&](auto&... sets) { ((size += (int)sets.Size()), ...); }, typeSets);
			return size;
		}

		template <typename T>
		uint32_t AddFrom(ContactConstraintTypeSet<T>& source, const int sourceIndex)
		{
			ContactConstraintTypeSet<T>& typeSet = GetTypeSet<T>();

			return typeSet.AddFrom(source, sourceIndex);
		}

		// Copies the constraint at 'sourceIndex' of another set to the end of this one, and returns its index here.
		uint32_t AddFrom(ContactConstraintSet& source, const int typeIndex, const int sourceIndex)
		{
			switch (typeIndex)
			{
			case (int)ContactConstraintType::RigidRigid:
				return AddFrom(source.GetTypeSet<RigidRigidContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::RigidRigidNonConvex:
				return AddFrom(source.GetTypeSet<RigidRigidNonConvexContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::RigidParticle:
				return AddFrom(source.GetTypeSet<RigidParticleContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::RigidSegment:
				return AddFrom(source.GetTypeSet<RigidSegmentContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::RigidTriangle:
				return AddFrom(source.GetTypeSet<RigidTriangleContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::ParticleParticle:
				return AddFrom(source.GetTypeSet<ParticleParticleContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::ParticleSegment:
				return AddFrom(source.GetTypeSet<ParticleSegmentContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::ParticleTriangle:
				return AddFrom(source.GetTypeSet<ParticleTriangleContactConstraint>(), sourceIndex);
			case (int)ContactConstraintType::SegmentSegment:
				return AddFrom(source.GetTypeSet<SegmentSegmentContactConstraint>(), sourceIndex);
			}

			return 0u;
		}

		template <typename T>
		bool RemoveAtSwapBack(int index, ContactConstraintHandle& swappedConstraint)
		{
			ContactConstraintTypeSet<T>& typeSet = GetTypeSet<T>();

			return typeSet.RemoveAtSwapBack(index, swappedConstraint);
		}

		bool RemoveAtSwapBack(int typeIndex, int index, ContactConstraintHandle& swappedConstraint)
		{
			switch (typeIndex)
			{
			case (int)ContactConstraintType::RigidRigid:
				return RemoveAtSwapBack<RigidRigidContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::RigidRigidNonConvex:
				return RemoveAtSwapBack<RigidRigidNonConvexContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::RigidParticle:
				return RemoveAtSwapBack<RigidParticleContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::RigidSegment:
				return RemoveAtSwapBack<RigidSegmentContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::RigidTriangle:
				return RemoveAtSwapBack<RigidTriangleContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::ParticleParticle:
				return RemoveAtSwapBack<ParticleParticleContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::ParticleSegment:
				return RemoveAtSwapBack<ParticleSegmentContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::ParticleTriangle:
				return RemoveAtSwapBack<ParticleTriangleContactConstraint>(index, swappedConstraint);
			case (int)ContactConstraintType::SegmentSegment:
				return RemoveAtSwapBack<SegmentSegmentContactConstraint>(index, swappedConstraint);
			}

			return false;
		}

		void Clear()
		{
			std::apply([](auto&... sets) { ((sets.Clear()), ...); }, typeSets);
		}
	};
}