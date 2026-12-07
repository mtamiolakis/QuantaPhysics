#pragma once

#include <QUANTA_API.h>

#include <Quanta/Collisions/TriggerEvents.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Shapes/ShapeType.h>

#include <vector>


namespace Quanta
{
	class PhysicsWorld;

	class QUANTA_API TriggerSystem
	{
	private:
		struct TriggerState
		{
			ColliderHandle collider;
			std::vector<ColliderHandle> previous;   // Sorted: last step's overlaps
			std::vector<ColliderHandle> current;    // Sorted: this step's overlaps
			std::vector<ColliderHandle> began;      // This step's changes, written by this trigger's task only
			std::vector<ColliderHandle> ended;
		};

		std::vector<TriggerState> triggers;     // Dense, removed by swapping with the last
		std::vector<int> triggerOfCollider;     // By collider id: its index in 'triggers', or -1

		struct EventLists
		{
			std::vector<TriggerBeginEvent> begin;
			std::vector<TriggerEndEvent> end;
		};

		EventLists events;							// This step's, valid until the next step
		std::vector<TriggerEndEvent> pendingEnd;	// From removals between steps, reported with the next step's events

		void UpdateTrigger(PhysicsWorld& world, TriggerState& state);

	public:
		// Shapes that can be triggers. 
		static bool SupportsShape(ShapeType type)
		{
			// TODO: convex hulls (needs hull vs soft point/segment/triangle tests)
			return type == ShapeType::Sphere || type == ShapeType::Box || type == ShapeType::Capsule;
		}

		void AddTrigger(ColliderHandle handle);
		void RemoveTrigger(ColliderHandle handle);       // End events for everything inside it
		void OnColliderRemoved(ColliderHandle handle);   // End events in every trigger it's inside

		void Update(PhysicsWorld& world, Collections::ThreadPool& threadPool);

		bool IsTrigger(ColliderHandle handle) const;
		TriggerEvents GetEvents() const { return { events.begin, events.end }; }
		Collections::Span<ColliderHandle> GetOverlaps(ColliderHandle handle) const;

		void Clear();
	};
}