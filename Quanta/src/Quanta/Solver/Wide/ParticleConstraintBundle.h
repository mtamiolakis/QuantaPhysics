#pragma once

#include <Quanta/Solver/Wide/SolverConstraint.h>
#include <Quanta/Solver/Wide/GatherScatter/ParticleGatherScatter.h>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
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

		// Adds a constraint in the next free lane and returns that lane
		int Add(Particle* const* laneParticles, const Source& constraint)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");

			const int lane = count++;
			SetLane(lane, laneParticles, constraint);
			return lane;
		}

		// Adds a constraint (it copies it) from another bundle into the first free lane of this bundle and returns the lane
 		int AddFrom(const ParticleConstraintBundle& from, const int fromLane)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");
			QT_ASSERT(fromLane >= 0 && fromLane < from.count, "Copying from a lane that isn't used");

			const int lane = count++;
			for (int p = 0; p < Traits::kParticles; p++)
				particles[p][lane] = from.particles[p][fromLane];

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
					particles[p][lane] = particles[p][last];

				Traits::Copy(data, lane, data, last);
				moved = last;
			}

			count--;
			PadLane(last);
			return moved;
		}

		// Replaces the constraint in a used lane: its values, or its particles too.
		void SetLane(const int lane, Particle* const* laneParticles, const Source& constraint)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			for (int p = 0; p < Traits::kParticles; p++)
				particles[p][lane] = laneParticles[p];

			Traits::Set(data, lane, constraint);
		}

	private:
		void PadLane(const int lane)
		{
			Traits::Pad(data, lane);
			for (int p = 0; p < Traits::kParticles; p++)
				particles[p][lane] = DummyParticle();
		}
	};
}