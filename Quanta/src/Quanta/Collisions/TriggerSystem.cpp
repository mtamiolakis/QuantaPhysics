#include <qtpch.h>

#include "TriggerSystem.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	void Quanta::TriggerSystem::AddTrigger(ColliderHandle handle)
	{
		if (IsTrigger(handle))
			return;

		if ((int)triggerOfCollider.size() <= (int)handle)
			triggerOfCollider.resize((int)handle + 1, -1);

		triggerOfCollider[handle] = (int)triggers.size();
		triggers.push_back({ handle });
	}

	void Quanta::TriggerSystem::RemoveTrigger(ColliderHandle handle)
	{
		if (!IsTrigger(handle))
			return;

		const int index = triggerOfCollider[handle];

		for (ColliderHandle visitor : triggers[index].current)
			pendingEnd.push_back(TriggerEndEvent(handle, visitor));

		// Remove swap back
		triggers[index] = std::move(triggers.back());
		triggerOfCollider[triggers[index].collider] = index;
		triggers.pop_back();
		triggerOfCollider[handle] = -1;
	}

	void Quanta::TriggerSystem::OnColliderRemoved(ColliderHandle handle)
	{
		RemoveTrigger(handle);

		// It leaves every trigger it was inside. Few triggers usually, so a scan is fine.
		for (TriggerState& state : triggers)
		{
			auto it = std::lower_bound(state.current.begin(), state.current.end(), handle);
			if (it != state.current.end() && *it == handle)
			{
				state.current.erase(it);
				pendingEnd.push_back(TriggerEndEvent(state.collider, handle));
			}
		}
	}

	bool Quanta::TriggerSystem::IsTrigger(ColliderHandle handle) const
	{
		return (int)handle >= 0 && (int)handle < (int)triggerOfCollider.size() && triggerOfCollider[handle] != -1;
	}

	Collections::Span<ColliderHandle> TriggerSystem::GetOverlaps(ColliderHandle handle) const
	{
		return triggers[triggerOfCollider[handle]].current;
	}

	void TriggerSystem::Clear()
	{
		triggers.clear();
		triggerOfCollider.clear();
		pendingEnd.clear();
	}

	void Quanta::TriggerSystem::Update(PhysicsWorld& world, Collections::ThreadPool& threadPool)
	{
		// Removal events from between the steps come first, then this step's.
		events.begin.clear();
		events.end.clear();
		events.end.insert(events.end.end(), pendingEnd.begin(), pendingEnd.end());
		pendingEnd.clear();

		// Each trigger only writes its own state.
		Utilities::ParallelFor(threadPool, (int)triggers.size(), 1, [&](int start, int end, int, int)
			{
				for (int t = start; t < end; t++)
					UpdateTrigger(world, triggers[t]);
			});

		// In trigger order: the same events in the same order every run.
		for (const TriggerState& state : triggers)
		{
			for(ColliderHandle visitor : state.began) 
				events.begin.push_back(TriggerBeginEvent(&world, state.collider, visitor));

			for (ColliderHandle visitor : state.ended) 
				events.end.push_back(TriggerEndEvent(state.collider, visitor));
		}
	}

	// Updates the trigger state
	void Quanta::TriggerSystem::UpdateTrigger(PhysicsWorld& world, TriggerState& state)
	{
		std::swap(state.previous, state.current);
		state.current.clear();
		state.began.clear();
		state.ended.clear();

		const Collider& trigger = world.colliders.colliders[state.collider];
		const Math::Pose& pose = world.colliders.worldPose[state.collider];
		const bool triggerIsStatic = trigger.owner.GetOwnerType() == OwnerType::None;
		const Math::Bounds bounds = world.shapes.ComputeBounds(trigger.shape, pose);

		world.broadPhase.Query(bounds, [&](ColliderHandle candidate)
			{
				if (candidate == state.collider)
					return true;

				const Collider& other = world.colliders.colliders[candidate];

				if (other.GetIsTrigger())
					return true;   // Triggers don't detect triggers
				if (!triggerIsStatic && other.owner.GetRawValue() == trigger.owner.GetRawValue())
					return true;   // Its own body
				if (triggerIsStatic && other.owner.GetOwnerType() == OwnerType::None)
					return true;   // Static in static: never changes
				if (!world.options.collisionMatrix.ShouldCollide(trigger.GetLayer(), other.GetLayer()))
					return true;
				if (!world.collisionFilter.ShouldCollide(state.collider, trigger.owner, candidate, other.owner))
					return true;

				bool inside = false;
				switch (trigger.shape.GetShapeType())
				{
				case ShapeType::Sphere:  inside = world.OverlapCollider(world.shapes.Get<Sphere>(trigger.shape), pose, candidate, other); break;
				case ShapeType::Box:     inside = world.OverlapCollider(world.shapes.Get<Box>(trigger.shape), pose, candidate, other); break;
				case ShapeType::Capsule: inside = world.OverlapCollider(world.shapes.Get<Capsule>(trigger.shape), pose, candidate, other); break;
				default: break;
				}

				if (inside)
					state.current.push_back(candidate);
				return true;
			});

		std::sort(state.current.begin(), state.current.end());
		state.current.erase(std::unique(state.current.begin(), state.current.end()), state.current.end());

		// One walk over both sorted lists: only in current, it began; only in previous, it ended.
		size_t i = 0, j = 0;
		while (i < state.previous.size() || j < state.current.size())
		{
			if (j == state.current.size() || (i < state.previous.size() && state.previous[i] < state.current[j]))
				state.ended.push_back(state.previous[i++]);
			else if (i == state.previous.size() || state.current[j] < state.previous[i])
				state.began.push_back(state.current[j++]);
			else
			{
				i++;
				j++;
			}
		}
	}

}