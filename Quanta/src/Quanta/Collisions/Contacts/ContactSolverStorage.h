#pragma once

#include <Quanta/Collisions/Contacts/ContactConstraint.h>
#include <Quanta/Handles/ContactConstraintHandle.h>

namespace Quanta
{
	// Where awake rigid contacts live: the solver's lanes.
	class ContactSolverStorage
	{
	public:
		virtual ~ContactSolverStorage() = default;

		virtual void AddContact(ContactConstraintHandle handle, const RigidRigidContactConstraint& contact) = 0;
		virtual void AddContact(ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact) = 0;
		virtual void RemoveContact(ContactConstraintHandle handle) = 0;

		virtual void ReadContact(ContactConstraintHandle handle, RigidRigidContactConstraint& outContact) const = 0;
		virtual void ReadContact(ContactConstraintHandle handle, RigidRigidNonConvexContactConstraint& outContact) const = 0;

		// Writes new values in place. Safe in parallel for different contacts. False if the point count changed.
		virtual bool TryUpdateContact(ContactConstraintHandle handle, const RigidRigidContactConstraint& contact) = 0;
		virtual bool TryUpdateContact(ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact) = 0;

		// A contact whose point count changed. Keeps its colour.
		virtual void MoveContact(ContactConstraintHandle handle, const RigidRigidContactConstraint& contact) = 0;
		virtual void MoveContact(ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact) = 0;

		// Whether any point pushed during this step. Clears that for the next step. Safe in parallel for different contacts.
		virtual bool WasContactSolved(const ContactConstraintHandle handle) = 0;
	};
}