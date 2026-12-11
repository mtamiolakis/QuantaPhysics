#include "Demolition.h"

namespace QuantaRenderer::Demos
{
	namespace qm = Quanta::Math;

	namespace
	{
		constexpr float kFloorSize = 40.0f;
		const qm::Quaternion kStandUp = qm::Quaternion::FromEulerDegrees(-90.0f, 0.0f, 0.0f);
		const qm::Vector3 kBrickSize(0.8f, 0.4f, 0.4f);
	}

	Demolition::Demolition()
		: PhysicsDemo(Quanta::PhysicsWorldConfiguration::Default(), Quanta::PhysicsWorldOptions::Default())
	{
		Quanta::PhysicsWorldOptions options = physicsWorld.GetWorldOptions();
		options.solverSubsteps = 6;
		physicsWorld.SetWorldOptions(options);

		Application::context.cameraView.position = { 0.0f, 4.0f, 14.0f };
		Application::context.cameraView.target = { 0.0f, 2.0f, 0.0f };

		staticColliders.push_back(Utilities::SpawnFloor(&physicsWorld, qm::Vector3::Zero(), kFloorSize, kFloorSize));

		bombShape = physicsWorld.AddSphereShape(Quanta::SphereDescription(0.2f));

		SpawnWall(qm::Vector3(-4.0f, 0.0f, 0.0f), 6, 10);

		// A curtain hanging from its top edge.
		Utilities::SkinnedClothOptions curtainOptions;
		curtainOptions.pinDirections = { qm::Vector3(0.0f, 1.0f, 0.0f) };
		Utilities::SpawnSkinnedCloth(physicsWorld, "./resources/ClothLargeLow.glb", "./resources/ClothLarge.glb", 1.0f,
			qm::Pose(qm::Vector3(2.0f, 2.5f, 0.0f), kStandUp), SKYBLUE, curtain, curtainOptions);

		softbodies.resize(3);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Ball.msh", "./resources/Ball.glb", 0.5f, 1.0f, qm::Pose(qm::Vector3(6.0f, 0.6f, -1.0f), kStandUp), ORANGE, softbodies[0]);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Torus.msh", "./resources/Torus.glb", 0.35f, 0.6f, qm::Pose(qm::Vector3(6.0f, 0.3f, 1.0f), kStandUp), Color{ 80, 190, 180, 255 }, softbodies[1]);
		Utilities::SpawnSkinnedSoftbody(physicsWorld, "./resources/Jelly_low.msh", "./resources/Jelly.glb", 0.3f, 1.0f, qm::Pose(qm::Vector3(7.5f, 0.0f, 0.0f), kStandUp), Color{ 230, 90, 140, 255 }, softbodies[2]);
	}

	Demolition::~Demolition()
	{
		for (Utilities::SkinnedSoftbody& softbody : softbodies)
			UnloadModel(softbody.model);

		UnloadModel(curtain.model);
	}

	void Demolition::SpawnWall(const qm::Vector3& base, int columns, int rows)
	{
		// Bricks laid in a running bond: every other row shifted by half a brick.
		for (int row = 0; row < rows; row++)
		{
			const float shift = (row % 2) * 0.5f * kBrickSize.x;
			for (int column = 0; column < columns; column++)
			{
				const qm::Vector3 position = base + qm::Vector3((column - 0.5f * columns) * kBrickSize.x + shift, (row + 0.5f) * kBrickSize.y, 0.0f);
				bricks.push_back(Utilities::SpawnCube(&physicsWorld, qm::Pose(position, qm::Quaternion::Identity()), kBrickSize));
			}
		}
	}

	void Demolition::Fire()
	{
		using namespace Quanta;

		const Camera3D& camera = Application::context.camera.Get();
		const qm::Vector3 eye(camera.position.x, camera.position.y, camera.position.z);
		const qm::Vector3 forward = (qm::Vector3(camera.target.x, camera.target.y, camera.target.z) - eye).Normalized();

		const RigidbodyHandle body = physicsWorld.AddRigidbody(RigidbodyDescription(), qm::Pose(eye + forward, qm::Quaternion::Identity()));
		physicsWorld.AddCollider(ColliderDescription(body, bombShape, qm::Pose::Identity()));

		const RigidbodyRef bomb = physicsWorld.GetRigidbodyRef(body);
		bomb.SetMass(2.0f);
		bomb.SetLinearVelocity(launchSpeed * forward);

		bombs.push_back({ body, fuseTime });
	}

	void Demolition::PreStep(float dt)
	{
		for (size_t i = 0; i < bombs.size(); )
		{
			bombs[i].fuse -= dt;
			if (bombs[i].fuse > 0.0f)
			{
				i++;
				continue;
			}

			explosion.position = physicsWorld.GetRigidbodyRef(bombs[i].body).GetPosition();
			physicsWorld.RemoveRigidbody(bombs[i].body);
			physicsWorld.Explode(explosion);

			bombs.erase(bombs.begin() + i);
		}
	}

	bool Demolition::OnDemoInput(const InputEvent& event)
	{
		if (event.key != KEY_SPACE || (event.type != InputEventType::KeyPressed && event.type != InputEventType::KeyReleased))
			return false;

		if (event.type == InputEventType::KeyPressed)
			Fire();

		return true;
	}

	void Demolition::SubmitDemo(RenderList& list)
	{
		for (const auto col : staticColliders)
			SubmitColliderShape(list, col, GRAY);

		for (const auto rb : bricks)
			SubmitRigidbodyColliderShapes(list, rb, Color{ 180, 85, 60, 255 });

		for (const Bomb& bomb : bombs)
		{
			// Dark gray when fired, red as the fuse runs out.
			const float left = std::clamp(bomb.fuse / fuseTime, 0.0f, 1.0f);
			const float blink = 0.5f + 0.5f * std::sin(40.0f * (1.0f - left) * (1.0f - left));
			const float t = (1.0f - left) * blink;
			const Color from = DARKGRAY;
			const Color to = RED;
			const Color color = {
				(unsigned char)(from.r + t * (to.r - from.r)),
				(unsigned char)(from.g + t * (to.g - from.g)),
				(unsigned char)(from.b + t * (to.b - from.b)),
				255 };

			SubmitRigidbodyColliderShapes(list, bomb.body, color);
		}

		for (Utilities::SkinnedSoftbody& softbody : softbodies)
			Utilities::SubmitSkinned(softbody, physicsWorld, list);

		Utilities::SubmitSkinned(curtain, physicsWorld, list, true);
	}

	void Demolition::DrawDescription()
	{
		ImGui::SeparatorText("Description");
		ImGui::TextWrapped("Press Space to fire a bomb from the camera. When its fuse runs out it explodes, pushing everything around it "
			"by the area facing the blast: full strength within the radius, fading to nothing over the falloff.");
	}

	void Demolition::DrawDemoGUI()
	{
		ImGui::SeparatorText("Explosion");
		ImGui::SliderFloat("Radius (m)", &explosion.radius, 0.0f, 5.0f);
		ImGui::SliderFloat("Falloff (m)", &explosion.falloff, 0.0f, 10.0f);
		ImGui::SliderFloat("Impulse per area", &explosion.impulsePerArea, 0.0f, 300.0f);

		ImGui::SeparatorText("Bomb");
		ImGui::SliderFloat("Fuse (s)", &fuseTime, 0.1f, 3.0f);
		ImGui::SliderFloat("Launch speed (m/s)", &launchSpeed, 5.0f, 40.0f);
	}
}
