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
			:bodies(), indexToHandle()
		{
			bodies.reserve(expectedBodyCount);
			indexToHandle.reserve(expectedBodyCount);
			activity.reserve(expectedBodyCount);
		}

		uint32_t Size() const
		{
			return bodies.size();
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

		uint32_t Add(const SoftbodyDescription& desc, Quanta::Math::Pose pose, SoftbodyHandle handle)
		{
			uint32_t index = indexToHandle.size();

			bodies.push_back(Softbody(desc, pose));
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

		/// <summary>
		/// Removes the body at the given 'index'
		/// </summary>
		/// <param name="index"></param>
		/// <param name="handle"></param>
		/// <param name="movedBodyIndex"></param>
		/// <param name="movedBodyHandle"></param>
		bool RemoveAtSwapBack(int index, SoftbodyHandle& swappedBody)
		{
			if (index >= Size())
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
