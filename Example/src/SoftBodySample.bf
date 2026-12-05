using System;
using Stampede2D;
using Stampede2D.Deformables;

namespace Example;

static class SoftBodySample
{
	public static int Run()
	{
		let world = scope PhysicsWorld(0);
		world.useWorldBounds = false;
		let ground = world.AddBody(.(0, -0.1f), isStatic: true);
		let groundToken = world.GetColliderToken(ground.AddBoxShape(4, 0.2f));
		var settings = world.solverSettings;
		settings.subSteps = 2;
		world.SetSolverSettings(settings);
		if (world.EnableSoftBodies(SoftBodySettings { particleCapacity = 3, constraintCapacity = 4, boundaryCapacity = 1, contactCapacity = 3 }) != .Success
			|| world.RegisterSoftBoundary(groundToken) != .Success)
			return 1;

		ParticleDef a = .{ position = .(-0.3f, 1), radius = 0.08f, inverseMass = 1 };
		ParticleDef b = a;
		b.position = .(0.3f, 1);
		ParticleDef c = a;
		c.position = .(0, 1.5f);
		if (world.CreateSoftParticle(a, let left) != .Success)
			return 1;
		if (world.CreateSoftParticle(b, let right) != .Success)
			return 1;
		if (world.CreateSoftParticle(c, let top) != .Success)
			return 1;
		if (world.AddSoftConstraint(.Stretch, left, right, default, SoftConstraints.StretchCompliance) != .Success
			|| world.AddSoftConstraint(.Stretch, right, top, default, SoftConstraints.StretchCompliance) != .Success
			|| world.AddSoftConstraint(.Stretch, top, left, default, SoftConstraints.StretchCompliance) != .Success
			|| world.AddSoftConstraint(.Area, left, right, top, SoftConstraints.AreaCompliance) != .Success)
			return 1;

		int contactTicks = 0;
		for (int i < 120)
		{
			world.Step();
			if (!world.TryGetSoftBodyStatus(let status) || status.lastResult != .Success)
				return 1;
			if (status.contactCount > 0)
				contactTicks++;
		}
		int lines = world.DebugLines(.SoftBodies, default);
		Console.WriteLine(scope $"Soft triangle: {contactTicks}/120 ticks with ground contact, {lines} debug lines");
		return contactTicks > 0 && lines == 30 ? 0 : 1;
	}
}
