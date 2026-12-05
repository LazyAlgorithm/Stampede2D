// Rapier2D side of `Example --bench`: the same scenes and constants as
// Example/src/Benchmarks.bf; change both together. Run tools/bench_rapier.sh.
#include "rapier.h"
#include <algorithm>
#include <atomic>
#include <cstring>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

constexpr int Warmup = 60, Frames = 240, Samples = 5, Rays = 1000, Casts = 200, Shots = 4;
constexpr float Dt = 1.0f / 60.0f;
static const char* Names[] = {"pyramid-1000", "circles-5000", "ragdolls-128", "tiles-100k", "queries", "ccd-wall"};

static void require(bool condition, const char* what) {
	if (!condition) {
		std::fprintf(stderr, "rapier: %s failed (status %d)\n", what, (int)r2LastStatus());
		std::exit(1);
	}
}

static void ok(const char* what) {
	require(r2LastStatus() == R2_OK, what);
}

static std::atomic<bool> counting;
static std::atomic<int> calls;
extern "C" void* __libc_malloc(size_t);
extern "C" void* __libc_calloc(size_t, size_t);
extern "C" void* __libc_realloc(void*, size_t);

static void count() {
	if (counting.load(std::memory_order_relaxed))
		calls.fetch_add(1, std::memory_order_relaxed);
}

extern "C" void* malloc(size_t size) {
	count();
	return __libc_malloc(size);
}

extern "C" void* calloc(size_t items, size_t size) {
	count();
	return __libc_calloc(items, size);
}

extern "C" void* realloc(void* memory, size_t size) {
	count();
	return __libc_realloc(memory, size);
}

static void startAudit() {
	calls = 0;
	counting = true;
}

static int stopAudit() {
	counting = false;
	return calls;
}

struct Hinge {
	R2RigidBodyHandle a, b;
	R2Vector localA, localB;
};

struct Scene {
	R2World* world;
	std::vector<R2RigidBodyHandle> dynamics;
	std::vector<Hinge> hinges;

	R2RigidBodyHandle add(float x, float y, R2ColliderDesc collider, bool isStatic, float friction = 0.4f) {
		collider.friction = friction;
		collider.density = 1.0f;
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
		R2Vector localA{x - pa.x, y - pa.y}, localB{x - pb.x, y - pb.y};
		r2JointDesc_SetLocalAnchor1(&desc, localA);
		r2JointDesc_SetLocalAnchor2(&desc, localB);
		r2JointDesc_SetContactsEnabled(&desc, 0);
		r2JointDesc_SetLimits(&desc, R2_AXIS_ANG_X, -1.0f, 1.0f);
		r2InsertImpulseJoint(a, b, &desc);
		ok("joint");
		hinges.push_back({a, b, localA, localB});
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
		float x = (i % 50) * 4.0f, y = (i / 50) * 4.0f;
		if (i % 2 == 0) s.addCircle(x, y, 0.5f, true); else s.addBox(x, y, 1, 1, true);
	}
}
static void continuousWall(Scene& s) {
	for (int i = 0; i < Shots; i++) {
		const float y = i * 6.0f;
		s.add(1, y, r2CuboidColliderDesc({0.05f, 2.0f}), true, 0);
		auto circle = r2BallColliderDesc(0.1f);
		// Match the explicit 1 kg projectile in Stampede.
		auto shot = s.add(0, y, circle, false, 0);
		require(r2RigidBody_SetAdditionalMass(shot, 1.0f - 0.01f * 3.141592653589793f, 1) == R2_OK,
		        "projectile mass");
		require(r2RigidBody_SetCcdEnabled(shot, 1) == R2_OK, "enable CCD");
	}
}

static int queryFrame(R2World* world, const R2SharedShape* ball, bool verify = false) {
	const auto query = r2DefaultQueryOptions();
	auto cast = r2DefaultShapeCastOptions();
	cast.max_time_of_impact = 6.0f;
	cast.target_distance = 0;
	cast.stop_at_penetration = 1;
	int found = 0;
	for (int i = 0; i < Rays + Casts; i++) {
		const int cell = i * 37 % 2000;
		const bool miss = i % 4 == 0;
		const R2Vector origin{(cell % 50) * 4.0f - 1.5f, (cell / 50) * 4.0f + (miss ? 2.0f : 0.0f)};
		const R2Vector direction{1, 0};
		const bool sweep = i >= Rays;
		float distance, normalX;
		if (sweep) {
			R2Pose pose{};
			pose.translation = origin;
			const auto hit = r2CastShape(world, &query, pose, direction, ball, cast);
			distance = hit.time_of_impact;
			normalX = hit.normal1.x;
		} else {
			const auto hit = r2CastRay(world, &query, origin, direction, 6.0f, 1);
			distance = hit.time_of_impact;
			normalX = hit.normal.x;
		}
		const auto status = r2LastStatus();
		found += status == R2_OK;
		if (verify) {
			require(status == (miss ? R2_NOT_FOUND : R2_OK), "query hit/miss");
			require(miss || (std::abs(distance - (sweep ? 0.5f : 1.0f)) <= 0.001f && normalX < -0.99f),
			        "nearest query distance and normal");
		}
	}
	return found;
}

static R2Vector worldAnchor(R2RigidBodyHandle body, R2Vector local) {
	const auto pose = r2RigidBody_Position(body);
	ok("joint body pose");
	const float c = std::cos(pose.rotation.angle), s = std::sin(pose.rotation.angle);
	return {pose.translation.x + c * local.x - s * local.y, pose.translation.y + s * local.x + c * local.y};
}

static float jointGap(const Scene& scene) {
	require(scene.hinges.size() == 1152, "joint count");
	float maximum = 0;
	for (const auto& hinge : scene.hinges) {
		const auto a = worldAnchor(hinge.a, hinge.localA), b = worldAnchor(hinge.b, hinge.localB);
		const auto gap = std::hypot(a.x - b.x, a.y - b.y);
		// Recorded, not gated: same as Benchmarks.bf.
		require(std::isfinite(gap), "joint anchor gap");
		maximum = std::max(maximum, gap);
	}
	return maximum;
}

using Clock = std::chrono::steady_clock;

static double elapsedUs(Clock::time_point start) {
	return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

static void run(int scene, const char* profile, const R2IntegrationParameters& params, int sample) {
	const bool audit = sample == Samples;
	if (audit) startAudit();
	const auto built = Clock::now();
	Scene s{r2NewWorld(), {}, {}};
	require(r2SetIntegrationParameters(s.world, &params) == R2_OK, "integration parameters");
	require(r2SetGravity(s.world, {0, scene == 5 ? 0.0f : -9.81f}) == R2_OK, "gravity");
	switch (scene) {
	case 0: pyramid(s); break;
	case 1: circles(s); break;
	case 2: ragdolls(s); break;
	case 3: tiles(s); break;
	case 4: queryField(s); break;
	case 5: continuousWall(s); break;
	}
	auto ball = scene == 4 ? r2BallSharedShape(0.5f) : nullptr;
	const double construction = elapsedUs(built);
	const int constructionCalls = audit ? stopAudit() : 0;

	if (scene == 4) {
		require(r2Step(s.world, nullptr, nullptr) == R2_OK, "query index initialization");
		queryFrame(s.world, ball, true);
	}
	double times[Frames] = {};
	int workloadCalls = 0, found = 0;
	float ccdError = 0;
	for (int frame = 0; frame < Warmup + Frames; frame++) {
		if (scene == 5) {
			for (int i = 0; i < Shots; i++) {
				require(r2RigidBody_SetTranslation(s.dynamics[i], {0, i * 6.0f}, 1) == R2_OK, "reset position");
				require(r2RigidBody_SetLinvel(s.dynamics[i], {100, 0}, 1) == R2_OK, "reset velocity");
			}
		}
		const bool measured = frame >= Warmup;
		if (audit && measured) startAudit();
		const auto start = !audit && measured ? Clock::now() : Clock::time_point{};
		R2Status status = R2_OK;
		if (scene == 4)
			found = queryFrame(s.world, ball);
		else
			status = r2Step(s.world, nullptr, nullptr);
		if (!audit && measured)
			times[frame - Warmup] = elapsedUs(start);
		if (audit && measured)
			workloadCalls += stopAudit();
		require(status == R2_OK, "step");
		if (scene == 4)
			require(found == 900, "query hit count");
		if (scene == 5) {
			for (const auto& shot : s.dynamics) {
				const auto error = std::abs(r2RigidBody_Position(shot).translation.x - 0.85f);
				require(error <= 0.015f, "CCD contact position");
				ccdError = std::max(ccdError, error);
			}
		}
	}

	float check = 1e30f;
	if (scene == 4) check = found;
	else if (scene == 5) check = ccdError;
	else {
		for (auto body : s.dynamics) {
			const float y = r2RigidBody_Position(body).translation.y;
			require(y >= -0.05f && y < 100.0f, "body center height");
			check = std::min(check, y);
		}
	}
	const float gap = scene == 2 ? jointGap(s) : 0;
	if (audit) {
		std::printf("audit %s %s %d %d - - %.6f %.6f -\n", Names[scene], profile,
		            constructionCalls, workloadCalls, check, gap);
	} else {
		std::printf("sample %s %s %d %.3f %.6f %.6f -\ntimes", Names[scene], profile, sample,
		            construction, check, gap);
		for (double time : times) std::printf(" %.3f", time);
		std::puts("");
	}
	std::fflush(stdout);
	if (ball) r2FreeSharedShape(ball);
	r2FreeWorld(s.world);
}

int main() {
	startAudit();
	void* volatile probe = malloc(128);
	require(probe && stopAudit() > 0, "heap counter probe");
	free(probe);
	const auto features = r2BuildFeatures();
	std::printf("rapier %s lanes=%u parallel=%u determinism=%u warmup=%d frames=%d samples=%d units=us\n",
	            r2Version(), features.simd_lanes, features.parallel, features.enhanced_determinism, Warmup, Frames, Samples);
	require(!features.parallel, "serial Rapier archive");
	for (const char* profile : {"default-solver", "one-substep"}) {
		auto params = r2DefaultIntegrationParameters();
		params.dt = Dt;
		params.lengthUnit = 1.0f;
		params.normalizedAllowedLinearError = 0.005f;
		if (std::strcmp(profile, "one-substep") == 0) {
			params.numSolverIterations = 1;
			params.numInternalPgsIterations = 8;
			params.numInternalStabilizationIterations = 3;
		}
		std::printf("profile %s dt=%.9g solver=%zu pgs=%zu stabilization=%zu slop=%.6f prediction=%.6f ccd=%zu min_ccd_dt=%.9g\n",
		            profile, params.dt, params.numSolverIterations, params.numInternalPgsIterations,
		            params.numInternalStabilizationIterations, params.normalizedAllowedLinearError,
		            params.normalizedPredictionDistance, params.maxCcdSubsteps, params.minCcdDt);
		for (int scene = 0; scene < 6; scene++) {
			if (scene == 4 && std::strcmp(profile, "one-substep") == 0)
				continue;
			for (int sample = 0; sample <= Samples; sample++)
				run(scene, profile, params, sample);
		}
	}
}
