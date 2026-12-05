using System;
using Stampede2D.Globals;

namespace Example;

// Cross-target invariants behind the golden matrix (tools/platform_evidence.py).
class PortabilityTests
{
	public static int Run()
	{
		int failures = 0;

		// Native int is 32-bit on wasm32 and 64-bit elsewhere: both hash as int32.
		for (int32 value in int32[?](0, 1, -1, int32.MaxValue, int32.MinValue))
		{
			if (PhysicsMath.Fnv1aHash(PhysicsMath.FnvOffsetBasis, (int)value) != PhysicsMath.Fnv1aHash(PhysicsMath.FnvOffsetBasis, value))
			{
				Console.WriteLine(scope $"FAIL int hash {value}");
				failures++;
			}
		}

		// (1 + 2^-12)^2 - 1 is 2^-11 when the product rounds first; a fused
		// multiply-add keeps the extra 2^-24.
		float a = 1.0f + 1.0f / 4096.0f;
		if (MultiplyAdd(a, a, -1.0f) != 1.0f / 2048.0f)
		{
			Console.WriteLine("FAIL a * b + c was contracted into a fused multiply-add");
			failures++;
		}

		Console.WriteLine(failures == 0 ? "portability: PASS" : "portability: FAIL");
		return failures == 0 ? 0 : 1;
	}

	[NoInline]
	private static float MultiplyAdd(float a, float b, float c) => a * b + c;
}
