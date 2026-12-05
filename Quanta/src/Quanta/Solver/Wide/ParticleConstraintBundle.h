#pragma once

#include <Quanta/Solver/Wide/SolverConstraint.h>
#include <Quanta/Solver/Wide/GatherScatter/ParticleGatherScatter.h>
#include <Quanta/Diagnostics/Assert.h>

#include <type_traits>

namespace Quanta
{
	// Whether the traits use the particles' positions from the start of the substep (for damping): static constexpr bool kUsesPreviousPositions.
	template <typename Traits, typename = void>
	struct UsesPreviousPositions : std::false_type {};

	template <typename Traits>
	struct UsesPreviousPositions<Traits, std::void_t<decltype(Traits::kUsesPreviousPositions)>> : std::bool_constant<Traits::kUsesPreviousPositions> {};

	// The lanes' previous positions: previous[p][lane]. Empty for the traits that don't use them.
	template <int N, int W, bool kStored>
	struct PreviousPositionLanes
	{
		const Math::Vector3* previous[N][W];

		void Set(const int p, const int lane, const Math::Vector3* position) { previous[p][lane] = position; }
		void Copy(const int p, const int lane, const PreviousPositionLanes& from, const int fromLane) { previous[p][lane] = from.previous[p][fromLane]; }
	};

	template <int N, int W>
	struct PreviousPositionLanes<N, W, false>
	{
		void Set(int, int, const Math::Vector3*) {}
		void Copy(int, int, const PreviousPositionLanes&, int) {}
	};

	// W constraints between particles, side by side. Its lanes must not share a particle: they come from one colour.
	// Lanes 0 .. count - 1 are used, the rest are padding.
	// The constraint's SolverConstraintTraits gives, besides the common members:
	//   static constexpr int kParticles                                     particles per constraint
	//   template <int W> struct Data                                        its own values, one array of W per field
	//   template <int W> static void Set(Data<W>&, int lane, const Source&) copies one constraint into a lane
	//   template <int W> static void Copy(Data<W>&, int lane, const Data<W>& from, int fromLane)   copies a lane
	//   template <int W> static void Pad(Data<W>&, int lane)                values that keep a padding lane's maths finite
	template <typename Traits, int W>
	struct alignas(W * sizeof(float)) ParticleConstraintBundle
	{
		using Source = typename Traits::Source;
		static constexpr int kLanes = W;

		typename Traits::template Data<W> data;
		Particle* particles[Traits::kParticles][W];   // particles[p][lane]: particle p of that lane's constraint
		PreviousPositionLanes<Traits::kParticles, W, UsesPreviousPositions<Traits>::value> previous;
		int count = 0;

		ParticleConstraintBundle() { Clear(); }

		// Every lane becomes padding.
		void Clear()
		{
			count = 0;
			for (int lane = 0; lane < W; lane++)
				PadLane(lane);
		}

		bool IsFull() const { return count == W; }
		bool IsEmpty() const { return count == 0; }

		// Adds a constraint in the next free lane and returns that lane. Without previous positions the lane points at the dummy one.
		int Add(Particle* const* laneParticles, const Source& constraint, const Math::Vector3* const* lanePrevious = nullptr)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");

			const int lane = count++;
			SetLane(lane, laneParticles, constraint, lanePrevious);
			return lane;
		}

		// Adds a constraint (it copies it) from another bundle into the first free lane of this bundle and returns the lane
 		int AddFrom(const ParticleConstraintBundle& from, const int fromLane)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");
			QT_ASSERT(fromLane >= 0 && fromLane < from.count, "Copying from a lane that isn't used");

			const int lane = count++;
			for (int p = 0; p < Traits::kParticles; p++)
			{
				particles[p][lane] = from.particles[p][fromLane];
				previous.Copy(p, lane, from.previous, fromLane);
			}

			Traits::Copy(data, lane, from.data, fromLane);
			return lane;
		}

		// Removes the given lane by swapping it with the last lane.
		// Returns the lane that moved into the removed lane's slot, or -1 when the removed lane was the last one
		int RemoveSwapBack(const int lane)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			const int last = count - 1;
			int moved = -1;

			if (lane != last)
			{
				for (int p = 0; p < Traits::kParticles; p++)
				{
					particles[p][lane] = particles[p][last];
					previous.Copy(p, lane, previous, last);
				}

				Traits::Copy(data, lane, data, last);
				moved = last;
			}

			count--;
			PadLane(last);
			return moved;
		}

		// Replaces the constraint in a used lane: its values, or its particles too.
		void SetLane(const int lane, Particle* const* laneParticles, const Source& constraint, const Math::Vector3* const* lanePrevious = nullptr)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			for (int p = 0; p < Traits::kParticles; p++)
			{
				particles[p][lane] = laneParticles[p];
				previous.Set(p, lane, lanePrevious ? lanePrevious[p] : DummyPreviousPosition());
			}

			Traits::Set(data, lane, constraint);
		}

	private:
		void PadLane(const int lane)
		{
			Traits::Pad(data, lane);
			for (int p = 0; p < Traits::kParticles; p++)
			{
				particles[p][lane] = DummyParticle();
				previous.Set(p, lane, DummyPreviousPosition());
			}
		}
	};
}