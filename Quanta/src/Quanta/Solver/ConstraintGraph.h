#pragma once

#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>
#include <Quanta/Joints/JointCollection.h>

#include <array>
#include <tuple>
#include <vector>
#include <cstdint>
#include <algorithm>
#include <type_traits>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace Quanta
{
	// Groups joints and contacts into colours: no two items in a colour move the same body, so a colour can be solved in parallel.
	// Built once per step. Static colliders, the world and kinematic bodies don't block a colour.
	class ConstraintGraph
	{
	public:
		static constexpr int kColourCount = 24;
		static constexpr int kDynamicColourCount = 20;   // Pairs of moving bodies use the low colours; items with one moving body fill from the top, so they're solved last.
		static constexpr int kSerial = kColourCount;     // The bucket for items that fit no colour, solved first on one thread.
		static constexpr int kMinColourSize = 32;        // Smaller colours go to the serial bucket: a colour costs a sync once it runs in parallel.

		template <typename T>
		struct Tag { using Type = T; };

		template <typename F>
		static void ForEachJointType(F&& f)
		{
			f(Tag<DistanceJoint_RigidRigid>{}); f(Tag<FixedJoint>{}); f(Tag<BallJoint>{}); f(Tag<HingeJoint>{}); f(Tag<SliderJoint>{});
		}

		template <typename F>
		static void ForEachContactType(F&& f)
		{
			f(Tag<RigidRigidContactConstraint>{}); f(Tag<RigidRigidNonConvexContactConstraint>{});
		}

		template <typename T>
		static constexpr bool IsContact = std::is_same_v<T, RigidRigidContactConstraint> || std::is_same_v<T, RigidRigidNonConvexContactConstraint>;

		// A constraint with resolved body indices
		struct Item
		{
			uint32_t index;
			int32_t bodyA;
			int32_t bodyB;
		};

		template <typename T>
		struct Items { std::vector<Item> indices; };

		// Indices into the active set's type sets.
		struct Colour
		{
			std::tuple<
				Items<DistanceJoint_RigidRigid>, Items<FixedJoint>, Items<BallJoint>, Items<HingeJoint>, Items<SliderJoint>,
				Items<RigidRigidContactConstraint>, Items<RigidRigidNonConvexContactConstraint>
			> items;

			template <typename T> std::vector<Item>& Get() { return std::get<Items<T>>(items).indices; }
			template <typename T> const std::vector<Item>& Get() const { return std::get<Items<T>>(items).indices; }

			size_t Size() const
			{
				size_t size = 0;
				std::apply([&](const auto&... lists) { ((size += lists.indices.size()), ...); }, items);
				return size;
			}

			// Calls f(Tag<T>, first, last) for the items[start, end) of this colour, counted across the types in order.
			template <typename F>
			void ForRange(const uint32_t start, const uint32_t end, F && f) const
			{
				uint32_t offset = 0;
				std::apply([&](const auto&... lists) { (VisitRange(lists, offset, start, end, f), ...); }, items);
			}

			template <typename T, typename F>
			static void VisitRange(const Items<T>& items, uint32_t& offset, const uint32_t start, const uint32_t end, F& f)
			{
				const uint32_t size = (uint32_t)items.indices.size();
				const uint32_t from = std::max(start, offset);
				const uint32_t to = std::min(end, offset + size);
				if (from < to)
					f(Tag<T>{}, items.indices.data() + (from - offset), items.indices.data() + (to - offset));

				offset += size;
			}

			void Clear() { std::apply([](auto&... lists) { (lists.indices.clear(), ...); }, items); }
		};

		struct Stats
		{
			int colours = 0;            // Total colours, after merging small colour sets.
			size_t items = 0;
			size_t serialItems = 0;
			size_t largestColour = 0;
		};

		std::array<Colour, kColourCount + 1> colours;   // The last one is the serial overflow bucket
		Stats stats;

		void Build(const RigidbodyCollection& rigidbodies, const ContactConstraintCollection& contacts, JointCollection& joints)
		{
			for (Colour& colour : colours)
				colour.Clear();

			unresolved = false;

			const RigidbodySet& bodies = rigidbodies.GetActiveSet();
			bodyMasks.assign(bodies.Size(), 0u);

			JointSet& jointSet = joints.GetActiveSet();
			const ContactConstraintSet& contactSet = contacts.GetActiveSet();

			ForEachJointType([&](auto tag)
				{
					using T = typename decltype(tag)::Type;
					const std::vector<T>& list = jointSet.GetTypeSet<T>().joints;
					for (uint32_t i = 0; i < (uint32_t)list.size(); i++)
						this->template Add<T>(bodies, i, BodyIndex(rigidbodies, list[i].bodyA), BodyIndex(rigidbodies, list[i].bodyB));
				});

			ForEachContactType([&](auto tag)
				{
					using T = typename decltype(tag)::Type;
					const std::vector<T>& list = contactSet.GetTypeSet<T>().constraints;
					for (uint32_t i = 0; i < (uint32_t)list.size(); i++)
						this->template Add<T>(bodies, i, BodyIndex(rigidbodies, list[i].ownerA), BodyIndex(rigidbodies, list[i].ownerB));
				});

			stats = {};
			for (int c = 0; c < kColourCount; c++)
			{
				const size_t size = colours[c].Size();
				if (size == 0)
					continue;

				if (size < kMinColourSize)
				{
					MoveToSerial(colours[c]);
					continue;
				}

				stats.colours++;
				stats.items += size;
				stats.largestColour = std::max(stats.largestColour, size);
			}

			stats.serialItems = colours[kSerial].Size();
			stats.items += stats.serialItems;

			builtBodyCount = bodies.Size();
			builtItemCount = CountItems(contacts, joints);
		}

		// Waking bodies mid-step appends bodies, joints and contacts to the active sets: the colours must be rebuilt for them.
		bool IsStale(const RigidbodyCollection& rigidbodies, const ContactConstraintCollection& contacts, JointCollection& joints) const
		{
			return unresolved || builtBodyCount != rigidbodies.GetActiveSet().Size() || builtItemCount != CountItems(contacts, joints);
		}

	private:
		std::vector<uint32_t> bodyMasks;   // The colours each awake body is already in
		size_t builtBodyCount = 0;
		size_t builtItemCount = 0;
		bool unresolved = true;

		static constexpr uint32_t kDynamicMask = (1u << kDynamicColourCount) - 1u;
		static constexpr uint32_t kStaticMask = ((1u << kColourCount) - 1u) & ~1u;   // Colours 1..23

		// The body's index in the active set, or -1 for the world and static colliders.
		int32_t BodyIndex(const RigidbodyCollection& rigidbodies, const RigidbodyHandle body)
		{
			if (!body.IsValid())
				return -1;

			const RigidbodyMemoryLocation& location = rigidbodies.handleToMemoryLocation[body];
			if (location.GetSetIndex() != 0)
			{
				unresolved = true;
				return -1;
			}

			return (int32_t)location.GetIndex();
		}

		int32_t BodyIndex(const RigidbodyCollection& rigidbodies, const OwnerHandle owner)
		{
			return owner.GetOwnerType() == OwnerType::Rigidbody ? BodyIndex(rigidbodies, RigidbodyHandle(owner.GetOwnerHandle())) : -1;
		}

		// A body blocks a colour only if corrections move it. Kinematic bodies don't.
		static int Node(const RigidbodySet& bodies, const int32_t body)
		{
			return body >= 0 && bodies.currState[body].invMass > 0.0f ? body : -1;
		}

		template <typename T>
		void Add(const RigidbodySet& bodies, const uint32_t index, const int32_t a, const int32_t b)
		{
			colours[Assign(Node(bodies, a), Node(bodies, b))].template Get<T>().push_back({ index, a, b });
		}

		// The first colour free for both nodes, marked as taken.
		int Assign(const int a, const int b)
		{
			if (a >= 0 && b >= 0)
			{
				const uint32_t free = ~(bodyMasks[a] | bodyMasks[b]) & kDynamicMask;
				if (free == 0)
					return kSerial;

				const int colour = LowestBit(free);
				bodyMasks[a] |= 1u << colour;
				bodyMasks[b] |= 1u << colour;
				return colour;
			}

			const int node = a >= 0 ? a : b;
			if (node < 0)
				return kSerial;   // Nothing moves: the colour doesn't matter

			const uint32_t free = ~bodyMasks[node] & kStaticMask;
			if (free == 0)
				return kSerial;

			const int colour = HighestBit(free);
			bodyMasks[node] |= 1u << colour;
			return colour;
		}

		void MoveToSerial(Colour& colour)
		{
			Colour& serial = colours[kSerial];
			auto move = [&](auto tag)
				{
					using T = typename decltype(tag)::Type;
					std::vector<Item>& from = colour.template Get<T>();
					std::vector<Item>& to = serial.template Get<T>();
					to.insert(to.end(), from.begin(), from.end());
					from.clear();
				};

			ForEachJointType(move);
			ForEachContactType(move);
		}

		static size_t CountItems(const ContactConstraintCollection& contacts, JointCollection& joints)
		{
			size_t count = 0;
			ForEachJointType([&](auto tag) { count += joints.GetActiveSet().GetTypeSet<typename decltype(tag)::Type>().Size(); });
			ForEachContactType([&](auto tag) { count += contacts.GetActiveSet().GetTypeSet<typename decltype(tag)::Type>().Size(); });
			return count;
		}

		static int LowestBit(const uint32_t value)
		{
#if defined(_MSC_VER)
			unsigned long index;
			_BitScanForward(&index, value);
			return (int)index;
#else
			return __builtin_ctz(value);
#endif
		}

		static int HighestBit(const uint32_t value)
		{
#if defined(_MSC_VER)
			unsigned long index;
			_BitScanReverse(&index, value);
			return (int)index;
#else
			return 31 - __builtin_clz(value);
#endif
		}
	};
}