#pragma once

#include <Quanta/Solver/Wide/SolverConstraint.h>
#include <Quanta/Solver/Wide/Joints/JointLanes.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Diagnostics/Assert.h>

namespace Quanta
{
	// W joints of one type, side by side. Lanes 0 .. count - 1 are used.
	// The joint's SolverConstraintTraits gives, besides the common members:
	//   template <int W> struct Data                                        its values
	//   template <int W> static void Set(Data<W>&, int lane, const Source&) copies one joint into a lane
	//   template <int W> static void Copy(Data<W>&, int lane, const Data<W>& from, int fromLane)   copies a lane
	template <typename Traits, int W>
	struct alignas(W * sizeof(float)) JointBundle
	{
		using Source = typename Traits::Source;
		static constexpr int kLanes = W;

		typename Traits::template Data<W> data;
		JointReactionLanes<W> reactions;
		int32_t handles[W];
		int count = 0;

		bool IsFull() const { return count == W; }
		bool IsEmpty() const { return count == 0; }

		// Adds a joint in the next free lane and returns that lane.
		int Add(const Source& joint, const JointHandle handle)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");

			const int lane = count++;
			Traits::Set(data, lane, joint);
			reactions.Clear(lane);
			handles[lane] = (int)handle;
			return lane;
		}

		// Copies a joint from another bundle into the next free lane and returns that lane.
		int AddFrom(const JointBundle& from, const int fromLane)
		{
			QT_ASSERT(!IsFull(), "The bundle is full");
			QT_ASSERT(fromLane >= 0 && fromLane < from.count, "Copying from a lane that isn't used");

			const int lane = count++;
			Traits::Copy(data, lane, from.data, fromLane);
			reactions.Copy(lane, from.reactions, fromLane);
			handles[lane] = from.handles[fromLane];
			return lane;
		}

		// Removes the given lane by swapping it with the last lane.
		// Returns the lane that moved into the removed lane's slot, or -1 when the removed lane was the last one.
		int RemoveSwapBack(const int lane)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			const int last = --count;
			if (lane == last)
				return -1;

			Traits::Copy(data, lane, data, last);
			reactions.Copy(lane, reactions, last);
			handles[lane] = handles[last];
			return last;
		}

		void ClearReactions()
		{
			for (int lane = 0; lane < count; lane++)
				reactions.Clear(lane);
		}

		// Calls f(handle) for each joint whose reaction reached its limits. 'impulseScale' turns a limit into a summed lambda.
		template <typename F>
		void ForEachBroken(const float impulseScale, F&& f) const
		{
			auto reached = [&](const Vector3Lanes<W>& impulse, const float limit, const int lane)
				{
					if (limit == FLT_MAX)
						return false;

					const float scaled = limit * impulseScale;
					return impulse.Get(lane).LengthSqr() >= scaled * scaled;
				};

			for (int lane = 0; lane < count; lane++)
			{
				if (reached(reactions.linear, data.breakForce[lane], lane) || reached(reactions.angular, data.breakTorque[lane], lane))
					f(JointHandle(handles[lane]));
			}
		}

		// Replaces the joint in a used lane. Its reaction stays.
		void SetLane(const int lane, const Source& joint)
		{
			QT_ASSERT(lane >= 0 && lane < count, "Not a used lane");

			Traits::Set(data, lane, joint);
		}
	};
}