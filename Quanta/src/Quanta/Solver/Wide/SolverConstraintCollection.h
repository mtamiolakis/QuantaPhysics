#pragma once

#include <Quanta/Solver/Wide/SolverConstraintTypeSet.h>
#include <Quanta/Solver/Wide/Soft/DistanceConstraintTraits.h>
#include <Quanta/Solver/Wide/Soft/TetrahedronVolumeConstraintTraits.h>
#include <Quanta/Solver/Wide/Soft/DihedralBendConstraintTraits.h>
#include <Quanta/Solver/Wide/Soft/SegmentBendConstraintTraits.h>
#include <Quanta/Solver/Wide/Soft/TetrahedronElasticityConstraintTraits.h>
#include <Quanta/Solver/Wide/Joints/RigidRigidDistanceJointTraits.h>
#include <Quanta/Solver/Wide/Joints/ParticleRigidDistanceJointTraits.h>
#include <Quanta/Solver/Wide/Joints/ParticleParticleDistanceJointTraits.h>
#include <Quanta/Solver/Wide/Joints/FixedJointTraits.h>
#include <Quanta/Solver/Wide/Joints/BallJointTraits.h>
#include <Quanta/Solver/Wide/Joints/HingeJointTraits.h>
#include <Quanta/Solver/Wide/Joints/SliderJointTraits.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidContactConstraint1.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidContactConstraint2.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidContactConstraint3.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidContactConstraint4.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidNonConvexContactConstraint1.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidNonConvexContactConstraint2.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidNonConvexContactConstraint3.h>
#include <Quanta/Solver/Wide/Contacts/RigidRigidNonConvexContactConstraint4.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

#include <algorithm>
#include <cstdint>
#include <tuple>
#include <type_traits>

namespace Quanta
{
	// Whether a constraint type is a contact: contacts solve in their own pass, after all joints.
	template <typename Traits, typename = void>
	struct IsContactTraits : std::false_type {};

	template <typename Traits>
	struct IsContactTraits<Traits, std::void_t<decltype(Traits::kIsContact)>> : std::bool_constant<Traits::kIsContact> {};

	// The solver's awake constraints, stored wide, grouped by color.
	template <int W>
	class SolverConstraintCollectionT
	{
	public:
		static constexpr int kLanes = W;

		template <typename T>
		SolverConstraintTypeSet<T, W>& GetTypeSet()
		{
			return std::get<SolverConstraintTypeSet<T, W>>(typeSets);
		}

		template <typename T>
		const SolverConstraintTypeSet<T, W>& GetTypeSet() const
		{
			return std::get<SolverConstraintTypeSet<T, W>>(typeSets);
		}

		template <typename Function>
		void ForEachTypeSet(Function&& function)
		{
			std::apply([&](auto&... sets) { (function(sets), ...); }, typeSets);
		}

		template <typename Function>
		void ForEachTypeSet(Function&& function) const
		{
			std::apply([&](const auto&... sets) { (function(sets), ...); }, typeSets);
		}

		// Removes every constraint of every type
		void Clear()
		{
			ForEachTypeSet([](auto& set) { set.Clear(); });
		}

		// Clears what the joints applied, at the start of a step.
		void ClearReactions()
		{
			ForEachTypeSet([](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (Set::Traits::kHasReaction)
					{
						for (uint32_t colour = 0; colour <= SolverColours::kSerial; colour++)
						{
							const uint32_t bundles = set.BundleCount(colour);
							for (uint32_t b = 0; b < bundles; b++)
								set.GetBundle(colour, b).ClearReactions();
						}
					}
				});
		}

		// Calls f(handle) for each joint whose reaction reached its limits.
		template <typename F>
		void ForEachBrokenJoint(const float impulseScale, F&& f) const
		{
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (Set::Traits::kHasReaction)
					{
						for (uint32_t colour = 0; colour <= SolverColours::kSerial; colour++)
						{
							const uint32_t bundles = set.BundleCount(colour);
							for (uint32_t b = 0; b < bundles; b++)
								set.GetBundle(colour, b).ForEachBroken(impulseScale, f);
						}
					}
				});
		}

		// Gets the number of bundles of every type in a colour
		uint32_t BundleCount(const uint32_t colour) const
		{
			uint32_t count = 0;
			ForEachTypeSet([&](const auto& set) { count += set.BundleCount(colour); });
			return count;
		}

		// Gets the number of softbody and joint bundles in a colour
		uint32_t NonContactBundleCount(const uint32_t colour) const
		{
			return BundleCount(colour) - ContactBundleCount(colour);
		}

		// Gets the number of contact bundles in a colour
		uint32_t ContactBundleCount(const uint32_t colour) const
		{
			uint32_t count = 0;
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (IsContactTraits<typename Set::Traits>::value)
						count += set.BundleCount(colour);
				});
			return count;
		}

		// Calls f(bundle) for the contact bundles [begin, end) of a colour, counting through the contact types as one list.
		template <typename F>
		void ForEachContactBundle(const uint32_t colour, const uint32_t begin, const uint32_t end, F&& f)
		{
			uint32_t offset = 0;
			ForEachTypeSet([&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (IsContactTraits<typename Set::Traits>::value)
					{
						const uint32_t count = set.BundleCount(colour);
						const uint32_t first = std::max(begin, offset);
						const uint32_t last = std::min(end, offset + count);

						for (uint32_t i = first; i < last; i++)
							f(set.GetBundle(colour, i - offset));

						offset += count;
					}
				});
		}

		// Gets the number of softbody and joint bundles in a colour that have a velocity pass
		uint32_t VelocityBundleCount(const uint32_t colour) const
		{
			uint32_t count = 0;
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (Set::Traits::kSolvesVelocity && !IsContactTraits<typename Set::Traits>::value)
						count += set.BundleCount(colour);
				});
			return count;
		}

		// Gets the relative cost of solving a colour's softbody and joint constraints
		uint32_t NonContactWorkCount(const uint32_t colour) const
		{
			uint32_t work = 0;
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (!IsContactTraits<typename Set::Traits>::value)
						work += set.BundleCount(colour) * (uint32_t)W * Set::Traits::kWorkPerConstraint;
				});
			return work;
		}

		// Gets the relative cost of solving a colour's contacts
		uint32_t ContactWorkCount(const uint32_t colour) const
		{
			uint32_t work = 0;
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (IsContactTraits<typename Set::Traits>::value)
						work += set.BundleCount(colour) * (uint32_t)W * Set::Traits::kWorkPerConstraint;
				});
			return work;
		}

		// Gets the number of all the constraints
		uint32_t ConstraintCount() const
		{
			uint32_t count = 0;
			ForEachTypeSet([&](const auto& set) { count += set.ConstraintCount(); });
			return count;
		}

		// Solves the softbody and joint bundles [begin, end) of a colour, counting through their types as one list.
		// Types switched off in the options are skipped.
		template <typename F>
		void SolveRange(const uint32_t colour, const uint32_t begin, const uint32_t end, const PhysicsWorldOptions& options, const SolverContext& context)
		{
			static_assert(Simd::kLanes<F> == W, "The register type must match the bundle width");

			uint32_t offset = 0;
			ForEachTypeSet([&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (!IsContactTraits<typename Set::Traits>::value)
					{
						const uint32_t count = set.BundleCount(colour);

						// This type's share of [begin, end).
						const uint32_t first = std::max(begin, offset);
						const uint32_t last = std::min(end, offset + count);

						if (first < last && Set::Traits::Enabled(options))
						{
							for (uint32_t i = first; i < last; i++)
								Set::Traits::template Solve<F>(set.GetBundle(colour, i - offset), context);
						}

						offset += count;
					}
				});
		}

		// Solves the contact bundles [begin, end) of a colour.
		template <typename F>
		void SolveContactRange(const uint32_t colour, const uint32_t begin, const uint32_t end, const SolverContext& context)
		{
			static_assert(Simd::kLanes<F> == W, "The register type must match the bundle width");

			ForEachTypeSet([&, offset = (uint32_t)0](auto& set) mutable
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (IsContactTraits<typename Set::Traits>::value)
					{
						const uint32_t count = set.BundleCount(colour);
						const uint32_t first = std::max(begin, offset);
						const uint32_t last = std::min(end, offset + count);

						for (uint32_t i = first; i < last; i++)
							Set::Traits::template Solve<F>(set.GetBundle(colour, i - offset), context);

						offset += count;
					}
				});
		}

		// Runs the velocity pass on the softbody and joint bundles [begin, end) of a colour, counting through the types that have one as one list.
		template <typename F>
		void SolveVelocityRange(const uint32_t colour, const uint32_t begin, const uint32_t end, const SolverContext& context)
		{
			static_assert(Simd::kLanes<F> == W, "The register type must match the bundle width");

			uint32_t offset = 0;
			ForEachTypeSet([&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (Set::Traits::kSolvesVelocity && !IsContactTraits<typename Set::Traits>::value)
					{
						const uint32_t count = set.BundleCount(colour);
						const uint32_t first = std::max(begin, offset);
						const uint32_t last = std::min(end, offset + count);

						for (uint32_t i = first; i < last; i++)
							Set::Traits::template SolveVelocity<F>(set.GetBundle(colour, i - offset), context);

						offset += count;
					}
				});
		}

		// Runs the velocity pass on the contact bundles [begin, end) of a colour.
		template <typename F>
		void SolveContactVelocityRange(const uint32_t colour, const uint32_t begin, const uint32_t end, const SolverContext& context)
		{
			static_assert(Simd::kLanes<F> == W, "The register type must match the bundle width");

			ForEachContactBundle(colour, begin, end, [&](auto& bundle)
				{
					using Traits = typename std::remove_reference_t<decltype(bundle)>::ContactTraits;
					Traits::template SolveVelocity<F>(bundle, context);
				});
		}

	private:
		std::tuple<
			SolverConstraintTypeSet<DistanceConstraint, W>,
			SolverConstraintTypeSet<TetrahedronVolumeConstraint, W>,
			SolverConstraintTypeSet<DihedralBendConstraint, W>,
			SolverConstraintTypeSet<TetrahedronElasticityConstraint, W>,
			SolverConstraintTypeSet<SegmentBendConstraint, W>,
			SolverConstraintTypeSet<DistanceJoint_RigidRigid, W>,
			SolverConstraintTypeSet<DistanceJoint_ParticleRigid, W>,
			SolverConstraintTypeSet<DistanceJoint_ParticleParticle, W>,
			SolverConstraintTypeSet<FixedJoint, W>,
			SolverConstraintTypeSet<BallJoint, W>,
			SolverConstraintTypeSet<HingeJoint, W>,
			SolverConstraintTypeSet<SliderJoint, W>,
			SolverConstraintTypeSet<RigidRigidContactConstraint1, W>,
			SolverConstraintTypeSet<RigidRigidContactConstraint2, W>,
			SolverConstraintTypeSet<RigidRigidContactConstraint3, W>,
			SolverConstraintTypeSet<RigidRigidContactConstraint4, W>,
			SolverConstraintTypeSet<RigidRigidNonConvexContactConstraint1, W>,
			SolverConstraintTypeSet<RigidRigidNonConvexContactConstraint2, W>,
			SolverConstraintTypeSet<RigidRigidNonConvexContactConstraint3, W>,
			SolverConstraintTypeSet<RigidRigidNonConvexContactConstraint4, W>
		> typeSets;
	};

	// The collection for the current lane width.
	using SolverConstraintCollection = SolverConstraintCollectionT<Simd::kWidth>;
}