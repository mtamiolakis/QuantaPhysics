#pragma once

#include <Quanta/Solver/Wide/SolverConstraint.h>
#include <Quanta/Collections/IdPool.h>
#include <Quanta/Diagnostics/Assert.h>

#include <cstdint>
#include <utility>
#include <vector>

namespace Quanta
{
	// The colours every constraint type shares: colour c is one solver stage for all of them.
	struct SolverColours
	{
		static constexpr uint32_t kCount = 64;
		static constexpr uint32_t kSerial = kCount;   // The bucket for constraints that fit no colour, solved serially before the rest.
	};

	// Where a constraint is located:
	// its colour, its bundle in that colour, and its lane in that bundle.
	struct SolverConstraintLocation
	{
		uint32_t colour = 0;
		uint32_t bundle = kInvalid;
		uint32_t lane = 0;

		bool IsValid() const { return bundle != kInvalid; }

		void Invalidate() { bundle = kInvalid; }

	private:
		static constexpr uint32_t kInvalid = UINT32_MAX;
	};

	// Holds per type constraints used in the solver.
	template <typename T, int W>
	class SolverConstraintTypeSet
	{
	public:
		using Traits = SolverConstraintTraits<T>;
		using Bundle = typename Traits::template Bundle<W>;

		// Bundle Lane->SolverId
		// SolverId is stable for each constraint in the solver. 
		// (The constraints internally may change place but this id will remain the same for as long as the constraint is in the solver)
		struct LaneOwners
		{
			uint32_t id[W];
		};

		struct Colour
		{
			std::vector<Bundle> bundles;
			std::vector<LaneOwners> owners;
		};

		// Adds a constraint to a colour and returns its solver id.
		// Args are forwarded to the bundle's add function.
		template <typename... Args>
		uint32_t Add(const uint32_t colour, Args&&... args)
		{
			QT_ASSERT(colour <= SolverColours::kSerial, "Not a colour");

			Colour& c = colours[colour];
			if (c.bundles.empty() || c.bundles.back().IsFull())
			{
				c.bundles.emplace_back();
				c.owners.emplace_back();
			}

			const uint32_t bundle = (uint32_t)c.bundles.size() - 1;
			const int lane = c.bundles[bundle].Add(std::forward<Args>(args)...);

			const uint32_t id = (uint32_t)ids.Get();
			if (id >= locations.size())
				locations.resize(id + 1);

			locations[id] = { colour, bundle, (uint32_t)lane };
			c.owners[bundle].id[lane] = id;
			count++;
			return id;
		}

		// Updates a constraint in place. 
		// Args are forwarded to the bundle's SetLane.
		template <typename... Args>
		void Update(const uint32_t id, Args&&... args)
		{
			QT_ASSERT(IsUsed(id), "Updating a solver constraint that doesn't exist");

			const SolverConstraintLocation& location = locations[id];
			colours[location.colour].bundles[location.bundle].SetLane((int)location.lane, std::forward<Args>(args)...);
		}

		// Removes a constraint. 
		void Remove(const uint32_t id)
		{
			// For removing we use remove swap back so that the colors stay dense.
			
			QT_ASSERT(IsUsed(id), "Removing a solver constraint that doesn't exist");
			

			const SolverConstraintLocation location = locations[id];
			Colour& c = colours[location.colour];
			Bundle& bundle = c.bundles[location.bundle];
			const uint32_t lastBundle = (uint32_t)c.bundles.size() - 1;

			// Inside its own bundle: the bundle's last lane fills the hole.
			const int moved = bundle.RemoveSwapBack((int)location.lane);
			if (moved >= 0)
				Moved(c, location.colour, location.bundle, moved, location.lane);

			// A bundle before the last is now one lane short: the colour's last constraint fills it.
			if (location.bundle != lastBundle)
			{
				Bundle& last = c.bundles[lastBundle];
				const int fromLane = last.count - 1;
				const uint32_t movedId = c.owners[lastBundle].id[fromLane];

				const int toLane = bundle.AddFrom(last, fromLane);
				c.owners[location.bundle].id[toLane] = movedId;
				locations[movedId] = { location.colour, location.bundle, (uint32_t)toLane };

				last.RemoveSwapBack(fromLane);   // Its last lane: nothing else moves
			}

			if (c.bundles.back().IsEmpty())
			{
				c.bundles.pop_back();
				c.owners.pop_back();
			}

			locations[id].Invalidate();
			ids.Release((int)id);
			count--;
		}

		bool IsUsed(const uint32_t id) const
		{
			return id < locations.size() && locations[id].IsValid();
		}

		const SolverConstraintLocation& GetLocation(const uint32_t id) const
		{
			QT_ASSERT(IsUsed(id), "Not a solver constraint");
			return locations[id];
		}

		Bundle& GetBundle(const uint32_t colour, const uint32_t bundle) { return colours[colour].bundles[bundle]; }
		const Bundle& GetBundle(const uint32_t colour, const uint32_t bundle) const { return colours[colour].bundles[bundle]; }

		uint32_t BundleCount(const uint32_t colour) const { return (uint32_t)colours[colour].bundles.size(); }
		uint32_t ConstraintCount() const { return count; }

		// Removes every constraint. Solver ids start over.
		void Clear()
		{
			for (Colour& c : colours)
			{
				c.bundles.clear();
				c.owners.clear();
			}
			locations.clear();
			ids.Clear();
			count = 0;
		}

	private:
		Colour colours[SolverColours::kCount + 1];   // The last one is the serial bucket
		std::vector<SolverConstraintLocation> locations;   // SolverId -> Memorylocation
		Collections::IdPool ids;
		uint32_t count = 0;

		// The constraint in 'fromLane' of a bundle moved to 'toLane' of the same bundle.
		void Moved(Colour& c, const uint32_t colour, const uint32_t bundle, const int fromLane, const uint32_t toLane)
		{
			const uint32_t movedId = c.owners[bundle].id[fromLane];
			c.owners[bundle].id[toLane] = movedId;
			locations[movedId] = { colour, bundle, toLane };
		}
	};
}