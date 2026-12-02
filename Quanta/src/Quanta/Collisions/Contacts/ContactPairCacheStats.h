#pragma once

namespace Quanta
{
	// How the last rigid flush went.
	struct ContactPairCacheStats
	{
		int contacts = 0;           // Rigid contacts after the flush
		int updatedContacts = 0;    // Found in the cache and updated in place
		int addedContacts = 0;      // New pairs
		int removedContacts = 0;    // Pairs gone, or no manifold
		int updatedPoints = 0;      // Points of the updated contacts
		int carriedAnchors = 0;     // Of those, points that kept their anchors
		int reusedContacts = 0;     // Kept as they were, without the narrow phase: the pair barely moved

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