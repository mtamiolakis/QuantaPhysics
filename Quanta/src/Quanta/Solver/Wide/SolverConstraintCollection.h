#pragma once

#include <Quanta/Solver/Wide/SolverConstraintTypeSet.h>
#include <Quanta/Solver/Wide/Soft/DistanceConstraintTraits.h>
#include <Quanta/Solver/Wide/Soft/VolumeConstraintTraits.h>
#include <Quanta/Solver/Wide/Joints/RigidRigidDistanceJointTraits.h>
#include <Quanta/Solver/Wide/Joints/ParticleRigidDistanceJointTraits.h>
#include <Quanta/Solver/Wide/Joints/ParticleParticleDistanceJointTraits.h>
#include <Quanta/Solver/Wide/Joints/FixedJointTraits.h>
#include <Quanta/Solver/Wide/Joints/BallJointTraits.h>
#include <Quanta/Solver/Wide/Joints/HingeJointTraits.h>
#include <Quanta/Solver/Wide/Joints/SliderJointTraits.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Simd/Wide.h>

#include <algorithm>
#include <cstdint>
#include <tuple>
#include <type_traits>

namespace Quanta
{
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

		// Gets the number of bundles in a colour that have a velocity pass
		uint32_t VelocityBundleCount(const uint32_t colour) const
		{
			uint32_t count = 0;
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;

					if constexpr (Set::Traits::kSolvesVelocity)
						count += set.BundleCount(colour);
				});
			return count;
		}

		// Gets the relative cost of solving a colour
		uint32_t WorkCount(const uint32_t colour) const
		{
			uint32_t work = 0;
			ForEachTypeSet([&](const auto& set)
				{
					using Set = std::remove_cv_t<std::remove_reference_t<decltype(set)>>;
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

		// Solves bundles [begin, end) of a colour, counting through every type's bundles as one list.
		// Types switched off in the options are skipped.
		template <typename F>
		void SolveRange(const uint32_t colour, const uint32_t begin, const uint32_t end, const PhysicsWorldOptions& options, const SolverContext& context)
		{
			static_assert(Simd::kLanes<F> == W, "The register type must match the bundle width");

			uint32_t offset = 0;
			ForEachTypeSet([&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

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
				});
		}

		// Runs the velocity pass on bundles [begin, end) of a colour, counting through the types that have one as one list.
		template <typename F>
		void SolveVelocityRange(const uint32_t colour, const uint32_t begin, const uint32_t end, const SolverContext& context)
		{
			static_assert(Simd::kLanes<F> == W, "The register type must match the bundle width");

			uint32_t offset = 0;
			ForEachTypeSet([&](auto& set)
				{
					using Set = std::remove_reference_t<decltype(set)>;

					if constexpr (Set::Traits::kSolvesVelocity)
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

	private:
		std::tuple<
			SolverConstraintTypeSet<DistanceConstraint, W>,
			SolverConstraintTypeSet<VolumeConstraint, W>,
			SolverConstraintTypeSet<DistanceJoint_RigidRigid, W>,
			SolverConstraintTypeSet<DistanceJoint_ParticleRigid, W>,
			SolverConstraintTypeSet<DistanceJoint_ParticleParticle, W>,
			SolverConstraintTypeSet<FixedJoint, W>,
			SolverConstraintTypeSet<BallJoint, W>,
			SolverConstraintTypeSet<HingeJoint, W>,
			SolverConstraintTypeSet<SliderJoint, W>
		> typeSets;
	};

	// The collection for the current lane width.
	using SolverConstraintCollection = SolverConstraintCollectionT<Simd::kWidth>;
}