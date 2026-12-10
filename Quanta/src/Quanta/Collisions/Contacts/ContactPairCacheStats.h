#pragma once

namespace Quanta
{
	/**
	 * @brief How the rigid contacts were found and updated in the last step. See PhysicsWorld::GetContactCacheStats.
	 * @ingroup Debugging
	 */
	struct ContactPairCacheStats
	{
		int contacts = 0;           ///< The number of rigid contacts after the step.
		int updatedContacts = 0;    ///< The contacts that were already there and were updated.
		int addedContacts = 0;      ///< The new contacts.
		int removedContacts = 0;    ///< The contacts that ended: the colliders separated, or stopped touching.
		int updatedPoints = 0;      ///< The points of the updated contacts.
		int carriedAnchors = 0;     ///< The updated points that kept their anchors, which keeps friction steady.
		int reusedContacts = 0;     ///< The contacts kept as they were, without running the narrow phase, because the pair barely moved.

		/** @brief Adds two stats field by field. */
		ContactPairCacheStats operator+(const ContactPairCacheStats& rhs)
		{
			ContactPairCacheStats res = {};

			res.contacts = contacts + rhs.contacts;
			res.updatedContacts = updatedContacts + rhs.updatedContacts;
			res.addedContacts = addedContacts + rhs.addedContacts;
			res.removedContacts = removedContacts + rhs.removedContacts;
			res.updatedPoints = updatedPoints + rhs.updatedPoints;
			res.carriedAnchors = carriedAnchors + rhs.carriedAnchors;
			res.reusedContacts = reusedContacts + rhs.reusedContacts;

			return res;
		}
	};
}