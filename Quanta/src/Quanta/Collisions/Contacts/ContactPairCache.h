#pragma once

#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Collisions/ColliderCollection.h>
#include <Quanta/Handles/ContactConstraintHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>
#include <Quanta/Collisions/ColliderPair.h>
#include <Quanta/Collisions/Contacts/ContactMatching.h>
#include <Quanta/Collisions/Contacts/ContactPairCacheStats.h>
#include <Quanta/Collisions/Contacts/ContactEvents.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>
#include <Quanta/Math/Math.h>

#include <cstdint>
#include <vector>
#include <tuple>
#include <utility>
#include <unordered_map>

namespace Quanta
{
	// The pose that the collision detected. Used to skip narrow phase on awake non-moving piles.
	struct ContactDetectionPose
	{
		Math::Vector3 offset;           // B's position minus A's, world
		Math::Quaternion rotationA;     // World
		Math::Quaternion rotationB;
		Math::Pose localA;
		Math::Pose localB;
		uint32_t generation = 0;        // Matches the cache's while the contact may be reused

		static ContactDetectionPose Make(const Math::Pose& poseA, const Math::Pose& poseB, const Math::Pose& localA, const Math::Pose& localB)
		{
			ContactDetectionPose pose;
			pose.offset = poseB.position - poseA.position;
			pose.rotationA = poseA.rotation;
			pose.rotationB = poseB.rotation;
			pose.localA = localA;
			pose.localB = localB;
			return pose;
		}
	};

	// A storage for contacts.
	// After narrow phase, contacts are added/updated/removed from the cache
	// The solver then gets the contacts from the cache.
	// This allows us to have persistent contacts, with friction anchors and contact events.
	class ContactPairCache
	{
	private:
		enum ContactFlags : uint8_t
		{
			Updated = 1 << 0,   // The narrow phase found this pair's manifold this step
			WasTouching = 1 << 1,   // Touched during the previous step: for begin and end events
			EventsEnabled = 1 << 2,   // Either collider wants begin and end events. Set when the contact is created
		};

		template <typename T>
		struct ConstraintStream
		{
			std::vector<T> constraints;				// Constraints.
			std::vector<ColliderPair> pairs;		// The pair that generated the constraint.
			std::vector<ContactDetectionPose> poses;// Where the pair's colliders were

			// Existing contacts whose point count changed: moved to their new lanes on one thread.
			std::vector<T> moves;
			std::vector<ContactConstraintHandle> moveHandles;

			void Clear()
			{
				constraints.clear();
				pairs.clear();
				poses.clear();
				moves.clear();
				moveHandles.clear();
			}
		};

		// Streams with Lists of contstaints (to be used for adding from multiple threads)
		struct alignas(64) ContactConstraintChannel
		{
			std::tuple<
				ConstraintStream<RigidRigidContactConstraint>,
				ConstraintStream<RigidRigidNonConvexContactConstraint>,
				ConstraintStream<RigidParticleContactConstraint>,
				ConstraintStream<RigidSegmentContactConstraint>,
				ConstraintStream<RigidTriangleContactConstraint>,
				ConstraintStream<ParticleParticleContactConstraint>,
				ConstraintStream<ParticleSegmentContactConstraint>,
				ConstraintStream<ParticleTriangleContactConstraint>,
				ConstraintStream<SegmentSegmentContactConstraint>
					> streams;

			int updatedContacts = 0;
			int updatedPoints = 0;
			int carriedAnchors = 0;
			int reusedContacts = 0;

			template <typename T>
			void Add(const T& constraint, ColliderPair pair)
			{
				ConstraintStream<T>& stream = std::get<ConstraintStream<T>>(streams);

				stream.constraints.push_back(constraint);
				stream.pairs.push_back(pair);
			}

			// Rigid pairs also keep the poses the contact was made at.
			template <typename T>
			void Add(const T& constraint, ColliderPair pair, const ContactDetectionPose& pose)
			{
				Add(constraint, pair);
				std::get<ConstraintStream<T>>(streams).poses.push_back(pose);
			}

			template <typename T>
			ConstraintStream<T>& Get()
			{
				return std::get<ConstraintStream<T>>(streams);
			}

			int ConstraintCount()
			{
				int cnt = 0;
				std::apply([&](auto&... s) { ((cnt += (int)s.constraints.size()), ...); }, streams);
				return cnt;
			}

			void Clear()
			{
				std::apply([](auto&... stream) { ((stream.Clear()), ...); }, streams);
				updatedContacts = updatedPoints = carriedAnchors = reusedContacts = 0;
			}
		};

		std::unordered_map<ColliderPair, ContactConstraintHandle, ColliderPair::Hash> pairToConstraint;	// Pair to ConstraintHandle
		std::vector<ColliderPair> constraintToPair;		// ConstraintHandle to Pair
		std::vector<uint8_t> constraintToPairFlags;		// ConstraintHandle to Flags

		std::vector<ContactDetectionPose> constraintToPose;	// ConstraintHandle to the poses its contact was made at

		uint32_t poseGeneration = 1;	// Bumped to forget every pose. Starts above the default, so new slots never match
		bool reuseEnabled = false;
		float reuseDistanceSqr = 0.0f;
		float reuseCosHalfAngle = 1.0f;

		std::vector<ContactConstraintChannel> pendingAdd;	// Per worker generated contacts
		std::vector<ContactEndEvent> pendingEnd; // Temporarily holds pairs that stopped colliding, to be reported with the next step's events.

		std::vector<ContactEvents> eventsPerBlock; // Added by multiple threads.
		ContactEvents contactEvents;
		ContactPairCacheStats stats;

		std::vector<ColliderPair> pairsToRemove; // We gather all pairs that are requrested for removal.

		// -- Softbody Contacts --

		static constexpr int kSoftTypeCount = (int)ContactConstraintType::SegmentSegment - (int)ContactConstraintType::RigidParticle + 1;

		template <typename T>
		static constexpr int SoftTypeIndex() { return (int)T::Type - (int)ContactConstraintType::RigidParticle; }

		std::vector<ColliderPair> softPairs[kSoftTypeCount];   // Per soft type, the pair of each active constraint, at the same index

		std::unordered_map<ColliderPair, uint32_t, ColliderPair::Hash> softRecords;   // Touching soft pairs that send events, with the step they last touched
		uint32_t softEventStep = 0;

		// Grows the per handle arrays to fit a handle.
		void EnsureHandle(ContactConstraintHandle handle)
		{
			const size_t index = (size_t)(int)handle;
			if (index >= constraintToPairFlags.size())
			{
				constraintToPairFlags.resize(index + 1, 0);
				constraintToPair.resize(index + 1);
				constraintToPose.resize(index + 1);
			}
		}

		template <typename T>
		void RemoveStale(ContactConstraintCollection& contactCollection)
		{
			std::vector<ContactConstraintHandle>& handles = contactCollection.GetActiveSet().GetTypeSet<T>().indexToHandle;

			for (int i = (int)handles.size() - 1; i >= 0; i--)
			{
				const ContactConstraintHandle handle = handles[i];
				uint8_t& flag = constraintToPairFlags[handle];

				if (flag & Updated)
				{
					flag &= ~Updated;
					continue;
				}

				const ColliderPair pair = constraintToPair[handle];

				if (flag & WasTouching)
					contactEvents.end.push_back(ContactEndEvent(pair));

				pairToConstraint.erase(pair);

				flag = 0;
				stats.removedContacts++;
				contactCollection.Remove(handle);
			}
		}

		// In block order, so the lanes come out the same on every run.
		template <typename T>
		void ApplyQueuedMoves(ContactConstraintCollection& contactCollection)
		{
			ContactSolverStorage& storage = contactCollection.GetSolverStorage();

			for (ContactConstraintChannel& channel : pendingAdd)
			{
				ConstraintStream<T>& stream = channel.Get<T>();

				for (size_t i = 0; i < stream.moves.size(); i++)
					storage.MoveContact(stream.moveHandles[i], stream.moves[i]);

				stream.moves.clear();
				stream.moveHandles.clear();
			}
		}

		// Adds all data from the streams to the collection
		template <typename T>
		ContactPairCacheStats AddQueued(ContactConstraintCollection& contactCollection, const ColliderCollection& colliders)
		{
			ContactPairCacheStats stats = {};

			for (ContactConstraintChannel& channel : pendingAdd)
			{
				ConstraintStream<T>& stream = channel.Get<T>();

				for (size_t i = 0; i < stream.constraints.size(); i++)
				{
					const ContactConstraintHandle handle = contactCollection.Add(stream.constraints[i]);
					const ColliderPair pair = stream.pairs[i];
					
					const bool events = colliders.GetInternalCollider(pair.First()).GetEnableContactEvents() ||
						colliders.GetInternalCollider(pair.Second()).GetEnableContactEvents();

					EnsureHandle(handle);
					constraintToPair[handle] = pair;
					constraintToPairFlags[handle] = 0;
					constraintToPose[handle] = stream.poses[i];
					constraintToPairFlags[handle] = events ? EventsEnabled : 0;

					const bool inserted = pairToConstraint.emplace(pair, handle).second;
				}

				stats.addedContacts += (int)stream.constraints.size();
				stats.updatedContacts += channel.updatedContacts;
				stats.updatedPoints += channel.updatedPoints;
				stats.carriedAnchors += channel.carriedAnchors;
				stats.reusedContacts += channel.reusedContacts;
				channel.updatedContacts = channel.updatedPoints = channel.carriedAnchors= channel.reusedContacts = 0;

				stream.Clear();
			}

			stats.contacts = (int)contactCollection.GetActiveSet().GetTypeSet<T>().Size();

			return stats;
		}

		template <typename T>
		void FlushSoftType(ContactConstraintCollection& contactCollection)
		{
			contactCollection.ClearType<T>();

			std::vector<ColliderPair>& pairs = softPairs[SoftTypeIndex<T>()];
			pairs.clear();

			for (ContactConstraintChannel& channel : pendingAdd)
			{
				ConstraintStream<T>& stream = channel.Get<T>();

				for (const T& constraint : stream.constraints)
					contactCollection.Add(constraint);

				pairs.insert(pairs.end(), stream.pairs.begin(), stream.pairs.end());

				stream.Clear();
			}
		}

		static uint64_t Key(ColliderHandle a, ColliderHandle b)
		{
			if (a > b)
				std::swap(a, b);
			return ((uint64_t)(uint32_t)(int)a << 32) | (uint64_t)(uint32_t)(int)b;
		}
	
		template <typename T>
		void GenerateContactEvents(ContactConstraintCollection& contactCollection, const PhysicsWorld* physicsWorld, Collections::ThreadPool& threadPool)
		{
			ContactConstraintTypeSet<T>& rigid = contactCollection.GetActiveSet().GetTypeSet<T>();
			ContactSolverStorage& storage = contactCollection.GetSolverStorage();

			eventsPerBlock.resize(Utilities::kBlocksPerWorker * threadPool.GetWorkerCount());
			for (ContactEvents& events : eventsPerBlock)
			{
				events.begin.clear();
				events.end.clear();
			}

			// Each contact writes only its own flags and lane.
			Utilities::ParallelFor(threadPool, (int)rigid.Size(), 256, [&](int start, int end, int, int block)
				{
					ContactEvents& events = eventsPerBlock[block];

					for (int i = start; i < end; i++)
					{
						const ContactConstraintHandle handle = rigid.indexToHandle[i];
						uint8_t& flag = constraintToPairFlags[handle];

						if (!(flag & EventsEnabled))
							continue;

						const bool touching = storage.WasContactSolved(handle);
						const bool wasTouching = (flag & WasTouching) != 0;

						if (touching && !wasTouching)
							events.begin.push_back(ContactBeginEvent(physicsWorld, constraintToPair[handle]));
						else if (!touching && wasTouching)
							events.end.push_back(ContactEndEvent(constraintToPair[handle]));

						if (touching)
							flag |= WasTouching;
						else
							flag &= ~WasTouching;
					}
				});

			// In block order so that we have events come out with the same order every time.
			for (const ContactEvents& events : eventsPerBlock)
			{
				contactEvents.begin.insert(contactEvents.begin.end(), events.begin.begin(), events.begin.end());
				contactEvents.end.insert(contactEvents.end.end(), events.end.begin(), events.end.end());
			}
		}

		// Records the soft pairs of type T that pushed during the last step: a begin event for each new one.
		template <typename T>
		void RecordSoftTouches(const ContactConstraintCollection& contactCollection, const ColliderCollection& colliders, const PhysicsWorld* physicsWorld)
		{
			const std::vector<T>& constraints = contactCollection.GetActiveSet().GetTypeSet<T>().constraints;
			const std::vector<ColliderPair>& pairs = softPairs[SoftTypeIndex<T>()];

			// A pair's constraints are mostly next to each other: skip repeats of the last one handled.
			ColliderPair last;
			bool hasLast = false;

			for (size_t i = 0; i < constraints.size(); i++)
			{
				if (constraints[i].totalCorrectionLambda <= 0.0f)
					continue;

				const ColliderPair pair = pairs[i];
				if (hasLast && pair == last)
					continue;
				last = pair;
				hasLast = true;

				// Self collision isn't a pair.
				if (pair.First() == pair.Second())
					continue;

				if (!colliders.GetInternalCollider(pair.First()).GetEnableContactEvents() &&
					!colliders.GetInternalCollider(pair.Second()).GetEnableContactEvents())
					continue;

				const auto [it, inserted] = softRecords.try_emplace(pair, softEventStep);
				if (inserted)
					contactEvents.begin.push_back(ContactBeginEvent(physicsWorld, pair));
				else
					it->second = softEventStep;
			}
		}

	public:

		// Prepares the add channels for workers (1 for each).
		void PrepareAddChannels(int channelCount)
		{
			// Ensure we have enough channels
			while (pendingAdd.size() < channelCount)
			{
				pendingAdd.push_back({});
			}
		}

		void ClearAllAddChannels()
		{
			// Clear streams of every channel
			for (int i = 0; i < pendingAdd.size(); i++)
			{
				pendingAdd[i].Clear();
			}
		}
		
		template <typename T>
		void ClearAddStreamsOfType()
		{
			// Clear streams of every channel
			for (int i = 0; i < pendingAdd.size(); i++)
			{
				pendingAdd[i].Get<T>().Clear();
			}
		}

		// Updates the constraint of the pair immediately if it exists or
		// queues a new constraint to be added on the next flush. Rigid pairs also keep the poses it was made at.
		template <typename T>
		void UpdateOrQueueAdd(int channel, const T& constraint, ColliderPair pair, ContactConstraintCollection& contactConstraints,
			const ContactDetectionPose& pose = {})
		{
			ContactDetectionPose stamped = pose;
			stamped.generation = poseGeneration;

			// For now we only cache rigid-rigid pairs.
			if constexpr (T::Type == ContactConstraintType::RigidRigid || T::Type == ContactConstraintType::RigidRigidNonConvex)
			{
				// No points: not marked, so FlushRigid removes the pair's contact if it had one.
				if (constraint.pointCount == 0)
					return;

				const auto it = pairToConstraint.find(pair);
				if (it != pairToConstraint.end())
				{
					const ContactConstraintHandle handle = it->second;

					int carried;
					if (contactConstraints.IsActive(handle))
					{
						ContactSolverStorage& storage = contactConstraints.GetSolverStorage();

						T updated;
						storage.ReadContact(handle, updated);
						carried = UpdateContactConstraint(constraint, updated);

						if (!storage.TryUpdateContact(handle, updated))
						{
							ConstraintStream<T>& stream = pendingAdd[channel].Get<T>();
							stream.moves.push_back(updated);
							stream.moveHandles.push_back(handle);
						}
					}
					else
					{
						carried = UpdateContactConstraint(constraint, contactConstraints.GetInternalContactConstraint<T>(handle));
					}

					constraintToPairFlags[handle] |= Updated;
					constraintToPose[handle] = stamped;

					ContactConstraintChannel& stats = pendingAdd[channel];
					stats.updatedContacts++;
					stats.updatedPoints += constraint.pointCount;
					stats.carriedAnchors += carried;

					return;
				}
				
				pendingAdd[channel].Add(constraint, pair, stamped);
			}
			else
			{
				pendingAdd[channel].Add(constraint, pair);
			}
		}

		// Keeps the pair's contact as it is, without the narrow phase, when its colliders barely moved relative to each other, didn't turn,
		// and kept their place on their bodies since the contact was made.
		bool TryReuse(int channel, ColliderPair pair, const Math::Pose& poseA, const Math::Pose& poseB, const Math::Pose& localA, const Math::Pose& localB)
		{
			if (!reuseEnabled)
				return false;

			const auto it = pairToConstraint.find(pair);
			if (it == pairToConstraint.end())
				return false;

			const ContactConstraintHandle handle = it->second;
			const ContactDetectionPose& detected = constraintToPose[handle];

			if (detected.generation != poseGeneration)
				return false;

			if (!(localA.position == detected.localA.position) || !(localA.rotation == detected.localA.rotation) ||
				!(localB.position == detected.localB.position) || !(localB.rotation == detected.localB.rotation))
				return false;

			if (((poseB.position - poseA.position) - detected.offset).LengthSqr() > reuseDistanceSqr)
				return false;

			if (std::abs(Math::Quaternion::Dot(poseA.rotation, detected.rotationA)) < reuseCosHalfAngle ||
				std::abs(Math::Quaternion::Dot(poseB.rotation, detected.rotationB)) < reuseCosHalfAngle)
				return false;

			constraintToPairFlags[handle] |= Updated;
			pendingAdd[channel].reusedContacts++;
			return true;
		}

		// Sets how far a pair must move/turn to keep its contact.
		void SetReuseTolerance(float distance, float angle)
		{
			reuseEnabled = distance > 0.0f && angle > 0.0f;
			reuseDistanceSqr = distance * distance;
			reuseCosHalfAngle = std::cos(0.5f * angle);
		}

		// Makes every pair regenerate contacts.
		void ForceClearDetectionPoses()
		{
			poseGeneration++;
		}

		// Flushes all queued rigid-rigid constraints into the constraint collection.
		void FlushRigid(ContactConstraintCollection& contactCollection, const ColliderCollection& colliders)
		{
			stats = {};

			{
				QT_PROFILE_SCOPE("Flush Rigid");


				{
				QT_PROFILE_SCOPE("Moves");
				// Point count changes, before anything else moves lanes.
				ApplyQueuedMoves<RigidRigidContactConstraint>(contactCollection);
				ApplyQueuedMoves<RigidRigidNonConvexContactConstraint>(contactCollection);
				}

				{
					QT_PROFILE_SCOPE("Remove Stale");
				// 1. Stale contacts. Backwards, since removal swaps the last contact into the removed one's place.
				RemoveStale<RigidRigidContactConstraint>(contactCollection);
				RemoveStale<RigidRigidNonConvexContactConstraint>(contactCollection);
				}

				{
					QT_PROFILE_SCOPE("Add");
				// 2. New pairs from every worker.
				int removed = stats.removedContacts;
				stats = AddQueued<RigidRigidContactConstraint>(contactCollection, colliders) +
					AddQueued<RigidRigidNonConvexContactConstraint>(contactCollection, colliders);
				stats.removedContacts = removed;
				}
			}
		}

		// Flushes all queued soft-rigid & soft-soft constraints into the constraint collection.
		void FlushSoft(ContactConstraintCollection& contactCollection)
		{
			// For now soft-soft & soft-rigid pairs do not utilize caching.
			// Just clear all the contacts from the constraint set and replace with the new.

			FlushSoftType<RigidParticleContactConstraint>(contactCollection);
			FlushSoftType<RigidSegmentContactConstraint>(contactCollection);
			FlushSoftType<RigidTriangleContactConstraint>(contactCollection);

			FlushSoftType<ParticleParticleContactConstraint>(contactCollection);
			FlushSoftType<ParticleSegmentContactConstraint>(contactCollection);
			FlushSoftType<ParticleTriangleContactConstraint>(contactCollection);

			FlushSoftType<SegmentSegmentContactConstraint>(contactCollection);
		}

		void ClearContactEvents()
		{
			contactEvents.begin.clear();
			contactEvents.end.assign(pendingEnd.begin(), pendingEnd.end());
			pendingEnd.clear();
		}

		void GenerateContactEvents(ContactConstraintCollection& contactCollection, const PhysicsWorld* physicsWorld, Collections::ThreadPool& threadPool)
		{
			GenerateContactEvents<RigidRigidContactConstraint>(contactCollection, physicsWorld, threadPool);
			GenerateContactEvents<RigidRigidNonConvexContactConstraint>(contactCollection, physicsWorld, threadPool);
		}

		// Soft contact events: begin for pairs that started pushing, end for recorded pairs that stopped.
		// isAwake(OwnerHandle) says if an owner is simulated: a pair whose owners are all asleep or static keeps its record.
		template <typename IsAwake>
		void GenerateSoftContactEvents(const ContactConstraintCollection& contactCollection, const ColliderCollection& colliders,
			const PhysicsWorld* physicsWorld, const IsAwake& isAwake)
		{
			softEventStep++;

			RecordSoftTouches<RigidParticleContactConstraint>(contactCollection, colliders, physicsWorld);
			RecordSoftTouches<RigidSegmentContactConstraint>(contactCollection, colliders, physicsWorld);
			RecordSoftTouches<RigidTriangleContactConstraint>(contactCollection, colliders, physicsWorld);
			RecordSoftTouches<ParticleParticleContactConstraint>(contactCollection, colliders, physicsWorld);
			RecordSoftTouches<ParticleSegmentContactConstraint>(contactCollection, colliders, physicsWorld);
			RecordSoftTouches<ParticleTriangleContactConstraint>(contactCollection, colliders, physicsWorld);
			RecordSoftTouches<SegmentSegmentContactConstraint>(contactCollection, colliders, physicsWorld);

			for (auto it = softRecords.begin(); it != softRecords.end();)
			{
				const ColliderPair pair = it->first;

				const bool touched = it->second == softEventStep;
				const bool asleep = !isAwake(colliders.GetInternalCollider(pair.First()).owner) &&
					!isAwake(colliders.GetInternalCollider(pair.Second()).owner);

				if (touched || asleep)
				{
					++it;
					continue;
				}

				contactEvents.end.push_back(ContactEndEvent(pair));
				it = softRecords.erase(it);
			}
		}

		// The pair's contact, if it has one.
		bool TryGetContact(const ColliderPair pair, ContactConstraintHandle& outHandle) const
		{
			const auto it = pairToConstraint.find(pair);
			if (it == pairToConstraint.end())
				return false;

			outHandle = it->second;
			return true;
		}

		// The pair of each active soft contact of type T, at the same index as the type set's constraints.
		template <typename T>
		const std::vector<ColliderPair>& GetSoftPairs() const
		{
			return softPairs[SoftTypeIndex<T>()];
		}

		const ContactEvents& GetContactEvents() const
		{
			return contactEvents;
		}
	
		// Removes all pairs involving the given collider
		void RemovePairsOf(ColliderHandle collider, ContactConstraintCollection& contactCollection)
		{
			// Collected first: erasing from the map while walking it would invalidate the walk.
			pairsToRemove.clear();
			for (const auto& [pair, handle] : pairToConstraint)
			{
				if (pair.First() == collider || pair.Second() == collider)
					pairsToRemove.push_back(pair);
			}

			for (const ColliderPair& pair : pairsToRemove)
			{
				const auto it = pairToConstraint.find(pair);
				const ContactConstraintHandle handle = it->second;

				if (constraintToPairFlags[handle] & WasTouching)
					pendingEnd.push_back(ContactEndEvent(pair));

				pairToConstraint.erase(it);
				constraintToPairFlags[handle] = 0;
				constraintToPair[handle] = ColliderPair();

				// By handle: works whichever set the contact is in.
				contactCollection.Remove(handle);
			}

			// Soft pairs: the end with the next step's events if it was touching.
			for (auto it = softRecords.begin(); it != softRecords.end();)
			{
				if (it->first.First() == collider || it->first.Second() == collider)
				{
					pendingEnd.push_back(ContactEndEvent(it->first));
					it = softRecords.erase(it);
				}
				else
				{
					++it;
				}
			}

			// Its soft constraints stay until the next flush, but no longer name the pair.
			for (std::vector<ColliderPair>& pairs : softPairs)
				for (ColliderPair& pair : pairs)
					if (pair.First() == collider || pair.Second() == collider)
						pair = ColliderPair();
		}

		const ContactPairCacheStats& GetStats() const
		{
			return stats;
		}
	
		// Clears everything. (Does not shrink memory)
		void Clear()
		{
			ClearAllAddChannels();

			contactEvents.begin.clear();
			contactEvents.end.clear();
			pendingEnd.clear();

			pairToConstraint.clear();
			constraintToPair.clear();
			constraintToPairFlags.clear();
			constraintToPose.clear();
			for (std::vector<ColliderPair>& pairs : softPairs)
				pairs.clear();
			softRecords.clear();
			stats = {};
		}
	};
}