#pragma once

namespace Quanta
{
	// How the last rigid flush went.
	struct ContactCacheStats
	{
		int contacts = 0;           // Rigid contacts after the flush
		int reusedContacts = 0;     // Found in the cache and updated in place
		int addedContacts = 0;      // New pairs
		int removedContacts = 0;    // Pairs gone, or no manifold
		int reusedPoints = 0;       // Points of the reused contacts
		int carriedAnchors = 0;     // Of those, points that kept their anchors
	};
}