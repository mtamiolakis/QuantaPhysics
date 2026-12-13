#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Softbodies/Softbody.h>

#include <Quanta/ActivityManager/BodyActivity.h>

namespace Quanta {

	struct QUANTA_API SoftbodySet
	{
	public:
		std::vector<SoftbodyHandle> indexToHandle;

		std::vector<Softbody> bodies;

		std::vector<BodyActivity> activity;

		SoftbodySet(int expectedBodyCount)
		{
			ReserveCapacity(expectedBodyCount);
		}

		uint32_t Size() const
		{
			return (uint32_t)bodies.size();
		}

		void ReserveCapacity(uint32_t expectedBodyCount)
		{
			// Already have the required capacity? Do nothing
			if (indexToHandle.capacity() >= expectedBodyCount)
				return;

			indexToHandle.reserve(expectedBodyCount);
			bodies.reserve(expectedBodyCount);
			activity.reserve(expectedBodyCount);
		}

		uint32_t Add(const SoftbodyDescription& desc, Math::Pose spawnPose, SoftbodyHandle handle)
		{
			uint32_t index = (uint32_t)indexToHandle.size();

			bodies.push_back(Softbody(desc, spawnPose));
			indexToHandle.push_back(handle);
			activity.push_back(BodyActivity(desc.sleepVelocityThreshold, desc.sleepTime));

			return index;
		}

		// Copies the body at 'sourceIndex' of another set to the end of this one, and returns its index here.
		uint32_t AddFrom(SoftbodySet& source, const int sourceIndex)
		{
			const uint32_t index = Size();

			indexToHandle.push_back(source.indexToHandle[sourceIndex]);
			bodies.push_back(std::move(source.bodies[sourceIndex]));
			activity.push_back(std::move(source.activity[sourceIndex]));

			return index;
		}

		// Removes the body at 'index' by moving the last body into its place. 'swappedBody' gets the moved body's handle, if any.
		bool RemoveAtSwapBack(int index, SoftbodyHandle& swappedBody)
		{
			if ((uint32_t)index >= Size())
			{
				return false;
			}

			const int lastIndex = Size() - 1;

			// Swap if not last
			if (index != lastIndex)
			{
				swappedBody = indexToHandle[lastIndex];

				bodies[index] = std::move(bodies[lastIndex]);
				activity[index] = std::move(activity[lastIndex]);
				indexToHandle[index] = swappedBody;
			}

			bodies.pop_back();
			activity.pop_back();
			indexToHandle.pop_back();

			return true;
		}

		void ClearForces()
		{
			for (Softbody& body : bodies)
				body.ClearForces();
		}

		void Clear()
		{
			bodies.clear();
			activity.clear();
			indexToHandle.clear();
		}
	};

}
