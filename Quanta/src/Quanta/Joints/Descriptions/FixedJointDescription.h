#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	struct FixedJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;
		float linearDamping = 0.02f;
		float angularDamping = 0.02f;
	public:
		bool enableCollision = false; // Should the two bodies of the constraint collide?

		FixedJointDescription(const RigidbodyHandle body, float compliance = 0.0f, float linearDamping = 1000.0f, float angularDamping = 1000.0f)
			: body(body), compliance(compliance), linearDamping(linearDamping), angularDamping(angularDamping)
		{}

		FixedJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, float compliance = 0.0f, float linearDamping = 1000.0f, float angularDamping = 1000.0f)
			: body(body), anchor(anchor), compliance(compliance), linearDamping(linearDamping), angularDamping(angularDamping)
		{}

		FixedJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f, float linearDamping = 1000.0f, float angularDamping = 1000.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance), linearDamping(linearDamping), angularDamping(angularDamping)
		{}

		RigidbodyHandle GetBody() const
		{
			return body;
		}

		const Math::Pose& GetAnchor() const
		{
			return anchor;
		}

		RigidbodyHandle GetConnectedBody() const
		{
			return connectedBody;
		}

		const Math::Pose& GetConnectedAnchor() const
		{
			return connectedAnchor;
		}

		float GetCompliance() const
		{
			return compliance;
		}

		float GetLinearDamping() const
		{
			return linearDamping;
		}

		float GetAngularDamping() const
		{
			return angularDamping;
		}
	};
}