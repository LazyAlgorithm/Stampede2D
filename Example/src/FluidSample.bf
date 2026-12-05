using System;
using Stampede2D;
using Stampede2D.Fluids;

namespace Example;

static class FluidSample
{
	public static int Run()
	{
		let world = scope PhysicsWorld(0);
		world.useWorldBounds = false;
		let ground = world.AddBody(.(0, -0.1f), isStatic: true);
		let wall = world.GetColliderToken(ground.AddBoxShape(4, 0.2f));
		FluidSettings settings = .{
			particleCapacity = 4, pairCapacity = 6, boundaryCapacity = 1, contactCapacity = 4,
			parameters = .{ particleMass = 0.0064f, particleRadius = 0.04f, supportRadius = 0.20f, restDensity = 1, viscosity = 0.3f }
		};
		if (world.EnableFluids(settings) != .Success || world.RegisterFluidBoundary(wall) != .Success)
			return 1;
		for (int i < 4)
			if (world.CreateFluidParticle(.(-0.12f + 0.08f * i, 0.5f), .Zero, ?) != .Success)
				return 1;

		int contactTicks = 0;
		for (int i < 120)
		{
			world.Step();
			if (!world.TryGetFluidStatus(let status) || status.result != .Success)
				return 1;
			if (status.contactCount > 0)
				contactTicks++;
		}

		DebugLine2D[32] lines = default;
		let before = world.ComputeStateHash();
		int written = world.DebugLines(.Fluids, lines);
		Console.WriteLine(scope $"Fluid sample: {contactTicks}/120 contact ticks, {written} particle debug lines");
		return contactTicks > 0 && written == lines.Count && world.ComputeStateHash() == before ? 0 : 1;
	}
}
