#pragma once

#include <stdint.h>

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	struct JointLimit
	{
		bool enabled = false;
		float restitution = 0.0f;
		float limit = 0.0f;
		float compliance = 0.0f;	// The limit compliance.
	};

	struct JointMotor
	{
		enum class Mode : uint8_t { Off, Velocity, Position };

		Mode mode = Mode::Off;
		float target = 0.0f;       // target velocity (rad/s or m/s) or target position (rad or m)
		float maxForce = FLT_MAX;  // the most force (or torque) the motor may apply: a weak motor gives way
		float compliance = 0.0f;   // Position mode: 0 holds exactly, higher acts like a spring toward the target
	};

	// ---- Mixed type joints ----
	struct LinkJointDescription
	{
	public:
		enum class LinkJointType
		{
			RigidWorld, SoftWorld, RigidRigid, SoftSoft, SoftRigid
		};

	private:
		LinkJointDescription::LinkJointType jointType;

		SoftbodyHandle softbody;
		int softbodyParticleIndex;
		SoftbodyHandle connectedSoftbody;
		int connectedSoftbodyParticleIndex;


		RigidbodyHandle rigidbody;
		Math::Vector3 anchor;
		RigidbodyHandle connectedRigidbody;
		Math::Vector3 connectedAnchor;

	public:
		
	
		float length = 1.0f;
		float compliance = 0.0f;
		float damping = 5.0f;
		bool enableCollision = false; // Should the two bodies of the constraint collide?

		/// <summary>
		/// Creates a link between a rigidbody and a world position.
		/// </summary>
		/// <param name="body">The body.</param>
		/// <param name="anchor">The local anchor of the body.</param>
		/// <param name="worldAnchor">The world position.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const Math::Vector3& worldAnchor, float length, float damping = 5.0f)
			: softbody(0), softbodyParticleIndex(0), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(body), anchor(anchor),
			connectedRigidbody(0), connectedAnchor(worldAnchor), jointType(LinkJointType::RigidWorld), length(length), damping(damping)
		{
		}
		
		/// <summary>
		/// Creates a link between two rigidbodies.
		/// </summary>
		/// <param name="body">The body.</param>
		/// <param name="anchor">The body's local anchor.</param>
		/// <param name="connectedBody">The connected body.</param>
		/// <param name="connectedAnchor">The connected body's local anchor.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const RigidbodyHandle body, const Math::Vector3& anchor, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length, float damping = 5.0f)
			: softbody(0), softbodyParticleIndex(0), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(body), anchor(anchor), 
			connectedRigidbody(connectedBody), connectedAnchor(connectedAnchor), jointType(LinkJointType::RigidRigid), length(length), damping(damping)
		{
		}

		/// <summary>
		/// Creates a link between a softbody and a world position.
		/// </summary>
		/// <param name="body">The softbody.</param>
		/// <param name="particleIndex">The particle of the softbody.</param>
		/// <param name="worldAnchor">The world position.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const SoftbodyHandle body, const int particleIndex, const Math::Vector3& worldAnchor, float length, float damping = 5.0f )
			: softbody(body), softbodyParticleIndex(particleIndex), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(0), anchor(),
			connectedRigidbody(0), connectedAnchor(worldAnchor), jointType(LinkJointType::SoftWorld), length(length), damping(damping)
		{}

		/// <summary>
		/// Creates a link between two softbodies.
		/// </summary>
		/// <param name="body">The softbody.</param>
		/// <param name="particleIndex">The softbody's particle index.</param>
		/// <param name="connectedBody">The connected softbody.</param>
		/// <param name="connectedParticleIndex">The connected softbody's particle index.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const SoftbodyHandle body, const int particleIndex, const SoftbodyHandle connectedBody, const int connectedParticleIndex, float length, float damping = 5.0f)
			: softbody(body), softbodyParticleIndex(particleIndex), connectedSoftbody(connectedBody), connectedSoftbodyParticleIndex(connectedParticleIndex), rigidbody(0), anchor(),
			connectedRigidbody(0), connectedAnchor(), jointType(LinkJointType::SoftSoft), length(length), damping(damping)
		{}

		/// <summary>
		/// Creates a link between a softbody and a rigidbody.
		/// </summary>
		/// <param name="body">The softbody.</param>
		/// <param name="particleIndex">The softbody's particle index.</param>
		/// <param name="connectedBody">The connected rigidbody.</param>
		/// <param name="connectedAnchor">The connected rigidbody local anchor.</param>
		/// <param name="length">The link's length.</param>
		LinkJointDescription(const SoftbodyHandle body, const int particleIndex, const RigidbodyHandle connectedBody, const Math::Vector3& connectedAnchor, float length, float damping = 5.0f)
			: softbody(body), softbodyParticleIndex(particleIndex), connectedSoftbody(0), connectedSoftbodyParticleIndex(0), rigidbody(0), anchor(),
			connectedRigidbody(connectedBody), connectedAnchor(connectedAnchor), jointType(LinkJointType::SoftRigid), length(length), damping(damping)
		{
		}

		LinkJointType GetJointType() const
		{
			return jointType;
		}

		SoftbodyHandle GetSoftbody() const
		{
			return softbody;
		}

		int GetParticleIndex() const
		{
			return softbodyParticleIndex;
		}

		SoftbodyHandle GetConnectedSoftbody() const
		{
			return connectedSoftbody;
		}

		int GetConnectedParticleIndex() const
		{
			return connectedSoftbodyParticleIndex;
		}

		RigidbodyHandle GetRigidbody() const
		{
			return rigidbody;
		}

		Math::Vector3 GetAnchor() const
		{
			return anchor;
		}

		RigidbodyHandle GetConnectedRigidbody() const
		{
			return connectedRigidbody;
		}

		Math::Vector3 GetConnectedAnchor() const
		{
			return connectedAnchor;
		}
	};

	
	// ---- Rigid-Rigid Joints ----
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

	struct BallJointDescription
	{
	public:
		// How the swing bounds around y and z combine.
		enum class SwingShape : uint8_t
		{
			Cone,
			Pyramid    // A rectangle of allowed directions, with corners.
		};

	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;                     // -1: the world
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;                                // Positional compliance

	public:
		bool enableCollision = false; // Should the two bodies of the constraint collide?

		// Optional limits, all off by default (a free ball joint). Angles in radians, min sides negative.
		// Swing around y tilts the x axis toward z, swing around z tilts it toward y.
		SwingShape swingShape = SwingShape::Cone;
		JointLimit swingYMin = {};
		JointLimit swingYMax = {};
		JointLimit swingZMin = {};
		JointLimit swingZMax = {};

		// Twist: rotation about the x axis.
		JointLimit twistMin = {};
		JointLimit twistMax = {};

		// The body hangs from the world at its origin.
		BallJointDescription(const RigidbodyHandle body, float compliance = 0.0f)
			: body(body), compliance(compliance)
		{}

		// The body hangs from the world at the anchor (relative to the body's origin).
		BallJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, float compliance = 0.0f)
			: body(body), anchor(anchor), compliance(compliance)
		{}

		// Two bodies joined at their anchors (each relative to its own body's origin).
		BallJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// A round cone: the x axes may tilt apart by up to 'halfAngle' in any direction.
		void SetSwingLimit(float halfAngle, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			SetSwingLimits(-halfAngle, halfAngle, -halfAngle, halfAngle, limitCompliance, restitution);
		}

		// Any cone: separate bounds in each direction (e.g. a shoulder lifts the arm far forward but little backward).
		void SetSwingLimits(float yMin, float yMax, float zMin, float zMax, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			swingYMin = { true, restitution, yMin, limitCompliance };
			swingYMax = { true, restitution, yMax, limitCompliance };
			swingZMin = { true, restitution, zMin, limitCompliance };
			swingZMax = { true, restitution, zMax, limitCompliance };
		}

		// Limits the twist about the x axis to [min, max].
		void SetTwistLimit(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			twistMin = { true, restitution, min, limitCompliance };
			twistMax = { true, restitution, max, limitCompliance };
		}

		RigidbodyHandle GetBody() const { return body; }
		const Math::Pose& GetAnchor() const { return anchor; }
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }
		float GetCompliance() const { return compliance; }
	};

	struct HingeJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;

	public:
		float linearDamping = 0.02f;
		float angularDamping = 0.02f;
		bool enableCollision = false;

		// Angle limits about the axis, in radians, B relative to A.
		JointLimit minLimit = {};
		JointLimit maxLimit = {};

		JointMotor motor = {};

		// The body turns about the world at its origin.
		HingeJointDescription(const RigidbodyHandle body, float compliance = 0.0f)
			: body(body), compliance(compliance)
		{}

		// The body turns about the world at the anchor (relative to the body's origin).
		HingeJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, float compliance = 0.0f)
			: body(body), anchor(anchor), compliance(compliance)
		{}

		// Two bodies joined at their anchors (each relative to its own body's origin).
		HingeJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// Limits the angle to [min, max] radians.
		void SetLimits(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			minLimit = { true, restitution, min, limitCompliance };
			maxLimit = { true, restitution, max, limitCompliance };
		}

		// Turns toward 'angle' radians. 'maxTorque' caps how hard; 'motorCompliance' > 0 makes it a spring.
		void SetMotorPosition(float angle, float maxTorque = FLT_MAX, float motorCompliance = 0.0f)
		{
			motor = { JointMotor::Mode::Position, angle, maxTorque, motorCompliance };
		}

		// Turns at 'speed' radians per second, with at most 'maxTorque'.
		void SetMotorVelocity(float speed, float maxTorque = FLT_MAX)
		{
			motor = { JointMotor::Mode::Velocity, speed, maxTorque, 0.0f };
		}

		void DisableMotor()
		{
			motor.mode = JointMotor::Mode::Off;
		}

		RigidbodyHandle GetBody() const { return body; }
		const Math::Pose& GetAnchor() const { return anchor; }
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }
		float GetCompliance() const { return compliance; }
	};

	struct SliderJointDescription
	{
	private:
		RigidbodyHandle body = -1;
		Math::Pose anchor = Math::Pose::Identity();
		RigidbodyHandle connectedBody = -1;
		Math::Pose connectedAnchor = Math::Pose::Identity();

		float compliance = 0.0f;

	public:
		float linearDamping = 0.02f;
		float angularDamping = 0.02f;
		bool enableCollision = false;

		// Distance limits along the axis, in metres, B relative to A.
		JointLimit minLimit = {};
		JointLimit maxLimit = {};

		// Position mode: a distance in metres
		// Velocity mode: m/s
		JointMotor motor = {};

		// The body slides along the world at its origin.
		SliderJointDescription(const RigidbodyHandle body, float compliance = 0.0f)
			: body(body), compliance(compliance)
		{}

		// The body slides along the world at the anchor (relative to the body's origin).
		SliderJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, float compliance = 0.0f)
			: body(body), anchor(anchor), compliance(compliance)
		{}

		// Two bodies joined at their anchors (each relative to its own body's origin).
		SliderJointDescription(const RigidbodyHandle body, const Math::Pose& anchor, const RigidbodyHandle connectedBody, const Math::Pose& connectedAnchor, float compliance = 0.0f)
			: body(body), anchor(anchor), connectedBody(connectedBody), connectedAnchor(connectedAnchor), compliance(compliance)
		{}

		// Limits the distance along the axis to [min, max] metres.
		void SetLimits(float min, float max, float limitCompliance = 0.0f, float restitution = 0.0f)
		{
			minLimit = { true, restitution, min, limitCompliance };
			maxLimit = { true, restitution, max, limitCompliance };
		}

		// Moves toward 'position' metres along the axis. 'maxForce' caps how hard; 'motorCompliance' > 0 makes it a spring.
		void SetMotorPosition(float position, float maxForce = FLT_MAX, float motorCompliance = 0.0f)
		{
			motor = { JointMotor::Mode::Position, position, maxForce, motorCompliance };
		}

		// Moves at 'speed' metres per second along the axis, with at most 'maxForce'.
		void SetMotorVelocity(float speed, float maxForce = FLT_MAX)
		{
			motor = { JointMotor::Mode::Velocity, speed, maxForce, 0.0f };
		}

		void DisableMotor()
		{
			motor.mode = JointMotor::Mode::Off;
		}

		RigidbodyHandle GetBody() const { return body; }
		const Math::Pose& GetAnchor() const { return anchor; }
		RigidbodyHandle GetConnectedBody() const { return connectedBody; }
		const Math::Pose& GetConnectedAnchor() const { return connectedAnchor; }
		float GetCompliance() const { return compliance; }
	};
}