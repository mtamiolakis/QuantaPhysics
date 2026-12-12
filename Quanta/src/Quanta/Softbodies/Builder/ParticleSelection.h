#pragma once

#include <QUANTA_API.h>
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Collections/Span.h>

#include <vector>

/**
 * @brief Finds particles in a softbody description, for pinning or attaching them.
 *
 * Each function appends the matching particles' indices to `out` and returns how many it added.
 * Positions are relative to the body's spawn pose, like the description's.
 * @ingroup Softbodies
 */
namespace Quanta::ParticleSelection
{
	/**
	 * @brief Finds the particles inside a box.
	 * @param desc The description.
	 * @param pose The box's center and rotation.
	 * @param halfExtents The box's half size.
	 * @param out Gets the particles.
	 * @return The number of particles added.
	 */
	QUANTA_API int InBox(const SoftbodyDescription& desc, const Math::Pose& pose, const Math::Vector3& halfExtents, std::vector<uint32_t>& out);

	/**
	 * @brief Finds the particles inside a sphere.
	 * @param desc The description.
	 * @param center The sphere's center.
	 * @param radius The sphere's radius.
	 * @param out Gets the particles.
	 * @return The number of particles added.
	 */
	QUANTA_API int InSphere(const SoftbodyDescription& desc, const Math::Vector3& center, float radius, std::vector<uint32_t>& out);

	/**
	 * @brief Finds the particles furthest along a direction, like the top edge of a cloth.
	 * @param desc The description.
	 * @param direction The direction. Doesn't need to be normalized.
	 * @param tolerance How far behind the furthest particle a particle may be.
	 * @param out Gets the particles.
	 * @return The number of particles added.
	 * @pre `direction` isn't zero.
	 */
	QUANTA_API int Furthest(const SoftbodyDescription& desc, const Math::Vector3& direction, float tolerance, std::vector<uint32_t>& out);

	/**
	 * @brief Finds the particles of a group.
	 * @param desc The description.
	 * @param groupIndex The group, an index into SoftbodyDescription::particleGroups.
	 * @param out Gets the particles.
	 * @return The number of particles added.
	 * @pre The group exists.
	 */
	QUANTA_API int InGroup(const SoftbodyDescription& desc, int groupIndex, std::vector<uint32_t>& out);
}