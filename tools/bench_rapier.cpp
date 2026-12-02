// Rapier2D side of `Example --bench`: the same scenes and constants as
// Example/src/Benchmarks.bf; change both together. Run tools/bench_rapier.sh.
#include "rapier.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

constexpr int Warmup = 60, Frames = 240, Characters = 100, Rays = 1000, Casts = 200;
static const char* Names[] = {"pyramid-1000", "circles-5000", "ragdolls-128", "tiles-100k", "queries", "characters-100", "rollback"};

static void ok(const char* what) {
	if (r2LastStatus() != R2_OK) { std::fprintf(stderr, "rapier: %s failed (%d)\n", what, (int)r2LastStatus()); std::exit(1); }
}

struct Scene {
	R2World* world;
	std::vector<R2RigidBodyHandle> dynamics;

	R2RigidBodyHandle add(float x, float y, R2ColliderDesc collider, bool isStatic) {
		collider.friction = 0.4f;
		collider.restitution = 0.0f;
		if (isStatic) {
			collider.position.translation = {x, y};
			r2InsertColliderWithoutParent(world, &collider);
			ok("static collider");
			return {};
		}
		auto desc = r2DynamicRigidBodyDesc();
		desc.position.translation = {x, y};
		auto body = r2InsertRigidBody(world, &desc);
		ok("body");
		// Match Stampede2D's default angular damping; sleeping off.
		r2RigidBody_SetAngularDamping(body, 0.5f);
		r2RigidBody_SetCanSleep(body, 0);
		r2InsertCollider(body, &collider);
		ok("collider");
		dynamics.push_back(body);
		return body;
	}
	R2RigidBodyHandle addBox(float x, float y, float width, float height, bool isStatic = false) {
		return add(x, y, r2CuboidColliderDesc({width * 0.5f, height * 0.5f}), isStatic);
	}
	R2RigidBodyHandle addCircle(float x, float y, float radius, bool isStatic = false) {
		return add(x, y, r2BallColliderDesc(radius), isStatic);
	}
	void joint(R2RigidBodyHandle a, R2RigidBodyHandle b, float x, float y) {
		auto desc = r2RevoluteJointDesc();
		auto pa = r2RigidBody_Position(a).translation, pb = r2RigidBody_Position(b).translation;
		r2JointDesc_SetLocalAnchor1(&desc, {x - pa.x, y - pa.y});
		r2JointDesc_SetLocalAnchor2(&desc, {x - pb.x, y - pb.y});
		r2JointDesc_SetContactsEnabled(&desc, 0);
		r2JointDesc_SetLimits(&desc, R2_AXIS_ANG_X, -1.0f, 1.0f);
		r2InsertImpulseJoint(a, b, &desc);
		ok("joint");
	}
};

static void pyramid(Scene& s) {
	s.addBox(0, -0.5f, 200, 1, true);
	int placed = 0;
	for (int row = 0; row < 45; row++)
		for (int i = 0; i < 45 - row && placed < 1000; i++, placed++)
			s.addBox((i - (44 - row) * 0.5f) * 1.05f, 0.5f + row, 1, 1);
}
static void circles(Scene& s) {
	s.addBox(0, -0.5f, 62, 1, true);
	s.addBox(-30.5f, 50, 1, 100, true);
	s.addBox(30.5f, 50, 1, 100, true);
	for (int i = 0; i < 5000; i++)
		s.addCircle(-29.7f + (i % 100) * 0.6f + (i / 100 % 2) * 0.05f, 0.3f + (i / 100) * 0.55f, 0.25f);
}
static void ragdolls(Scene& s) {
	s.addBox(0, -0.5f, 200, 1, true);
	for (int i = 0; i < 128; i++) {
		float x = (i % 16) * 3.0f - 22.5f, y = 2.0f + (i / 16) * 3.0f;
		auto torso = s.addBox(x, y, 0.4f, 0.8f);
		s.joint(torso, s.addCircle(x, y + 0.62f, 0.2f), x, y + 0.42f);
		for (int side = -1; side <= 1; side += 2) {
			auto upperArm = s.addBox(x + side * 0.4f, y + 0.3f, 0.4f, 0.15f);
			s.joint(torso, upperArm, x + side * 0.2f, y + 0.3f);
			s.joint(upperArm, s.addBox(x + side * 0.8f, y + 0.3f, 0.4f, 0.15f), x + side * 0.6f, y + 0.3f);
			auto thigh = s.addBox(x + side * 0.12f, y - 0.65f, 0.18f, 0.45f);
			s.joint(torso, thigh, x + side * 0.12f, y - 0.41f);
			s.joint(thigh, s.addBox(x + side * 0.12f, y - 1.12f, 0.18f, 0.45f), x + side * 0.12f, y - 0.89f);
		}
	}
}
static void tiles(Scene& s) {
	for (int row = 0; row < 100; row++)
		for (int column = 0; column < 1000; column++)
			s.addBox(column - 499.5f, -0.5f - row, 1, 1, true);
	for (int i = 0; i < 500; i++) {
		float x = -400.0f + i * 1.6f;
		if (i % 2 == 0) s.addCircle(x, 2.0f, 0.4f); else s.addBox(x, 2.0f, 0.8f, 0.8f);
	}
}
static void queryField(Scene& s) {
	for (int i = 0; i < 2000; i++) {
		float x = (i % 50) * 3.0f, y = (i / 50) * 3.0f;
		if (i % 2 == 0) s.addCircle(x, y, 0.5f, true); else s.addBox(x, y, 1, 1, true);
	}
}
static void characterFloor(Scene& s) {
	for (int column = 0; column < 240; column++)
		s.addBox(column - 119.5f, column % 10 == 0 ? -0.3f : -0.5f, 1, 1, true);
}

static int queryFrame(R2World* world, const R2SharedShape* ball) {
	auto query = r2DefaultQueryOptions();
	auto cast = r2DefaultShapeCastOptions();
	cast.max_time_of_impact = 10.0f;
	int found = 0;
	for (int i = 0; i < Rays + Casts; i++) {
		R2Vector origin{(i * 37 % 1500) * 0.1f, (i * 91 % 1200) * 0.1f};
		float angle = i * 0.7391f;
		R2Vector direction{std::cos(angle), std::sin(angle)};
		if (i < Rays) {
			r2CastRay(world, &query, origin, direction, 20.0f, 1);
		} else {
			R2Pose pose{};
			pose.rotation.angle = 0;
			pose.translation = origin;
			r2CastShape(world, &query, pose, direction, ball, cast);
		}
		found += r2LastStatus() == R2_OK;
	}
	return found;
}

int main() {
	for (int scene = 0; scene < 7; scene++) {
		Scene s{r2NewWorld(), {}};
		r2SetGravity(s.world, {0, -9.81f});
		r2SetTimeStep(s.world, 1.0f / 60.0f);
		if (scene == 0) pyramid(s);
		else if (scene == 1) circles(s);
		else if (scene == 2 || scene == 6) ragdolls(s);
		else if (scene == 3) tiles(s);
		else if (scene == 4) queryField(s);
		else characterFloor(s);

		auto ball = r2BallSharedShape(0.5f);
		auto capsule = r2CapsuleSharedShape({0, -0.5f}, {0, 0.5f}, 0.3f);
		auto controller = r2NewKinematicCharacterController();
		r2KinematicCharacterController_SetOffset(controller, {0.01f, 0});
		r2KinematicCharacterController_SetAutostep(controller, 1, {0.25f, 0}, {0.1f, 0}, 0);
		r2KinematicCharacterController_SetSnapToGround(controller, 1, {0.2f, 0});
		ok("controller");
		R2Vector at[Characters];
		float fall[Characters] = {};
		bool grounded[Characters] = {};
		for (int i = 0; i < Characters; i++) at[i] = {-95.0f + i * 1.9f, 1.2f};

		double total = 0, check = 0;
		for (int frame = 0; frame < Warmup + Frames; frame++) {
			if (scene == 6) { r2Step(s.world, nullptr, nullptr); ok("step"); }
			auto start = std::chrono::steady_clock::now();
			if (scene == 6) {
				auto bytes = r2SerializeWorld(s.world);
				ok("serialize");
				auto view = r2Bytes_Data(bytes);
				auto restored = r2DeserializeWorld(view.data, view.count);
				ok("deserialize");
				r2FreeBytes(bytes);
				r2FreeWorld(s.world);
				s.world = restored;
			} else {
				r2Step(s.world, nullptr, nullptr);
				ok("step");
			}
			if (scene == 4) check = queryFrame(s.world, ball);
			if (scene == 5) {
				auto query = r2DefaultQueryOptions();
				for (int i = 0; i < Characters; i++) {
					fall[i] = grounded[i] ? 0.0f : fall[i] - 9.81f / 60.0f;
					R2Vector want{(i % 2 == 0 ? 2.0f : -2.0f) / 60.0f, (grounded[i] ? -1.0f : fall[i]) / 60.0f};
					R2Pose pose{};
					pose.translation = at[i];
					auto moved = r2KinematicCharacterController_MoveShape(s.world, &query, controller, 1.0f / 60.0f, capsule, pose, want);
					ok("move");
					at[i].x += moved.translation.x;
					at[i].y += moved.translation.y;
					grounded[i] = moved.grounded;
				}
			}
			if (frame >= Warmup)
				total += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
		}

		if (scene == 5) {
			check = at[0].y;
			for (auto p : at) check = std::min<double>(check, p.y);
		} else if (scene == 6) {
			// Handles belong to the world that was replaced; query by count only.
			check = 0;
		} else if (scene != 4) {
			check = 1e30;
			for (auto body : s.dynamics) check = std::min<double>(check, r2RigidBody_Position(body).translation.y);
		}
		std::printf("%s %.3f %.2f\n", Names[scene], total / Frames, check);
		std::fflush(stdout);
		r2FreeKinematicCharacterController(controller);
		r2FreeSharedShape(capsule);
		r2FreeSharedShape(ball);
		r2FreeWorld(s.world);
	}
}
