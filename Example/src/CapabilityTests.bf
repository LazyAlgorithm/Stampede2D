using System;
using System.Collections;
using System.IO;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Joints;

namespace Example;

// Headless checks that the capability report matches behavior and that
// docs/api-stability.md classifies every public type. `Example --test-capabilities`.
public static class CapabilityTests
{
	private static int checks;
	private static int failures;

	private static void Check(bool condition, StringView what)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {what}");
		}
	}

	public static int Run()
	{
		checks = 0;
		failures = 0;
		CapabilityReport report = .Current;

		TestShapes(report);

		for (var value in Enum.GetValues<JointType>())
			Check(report.Supports(value) == (value != .None), scope $"joint bit {value}");

		Check(report.extensions == (.SoftBodies | .Cloth | .ClothSelfCollision | .Fluids | .Fracture),
			"world-owned soft-body, cloth, fluid and fracture capabilities");
		Check(report.maxFracturesPerTick == PhysicsWorld.MaxFracturesPerTick
			&& report.maxPendingFractures == PhysicsWorld.MaxPendingFractures, "fracture capability limits");
		Check(report.replay.HasFlag(.DebugCapture) && report.maxReplayCaptureBytes == PhysicsWorld.MaxReplayCaptureBytes
			&& report.maxCcdWitnesses == PhysicsWorld.MaxCcdWitnesses
			&& report.replayCaptureVersion == PhysicsWorld.ReplayCaptureVersion, "debug replay capability");
		Check(report.limits.HasFlag(.PlatformCertificationPending), "certification pending");
		Check(report.limits.HasFlag(.PreOnePointZeroApi) == (Stampede2D.Version.Major == 0), "pre-1.0 flag");

#if STAMPEDE_NO_THREADS
		bool builtIn = false;
#else
		bool builtIn = true;
#endif
		PhysicsWorld threaded = scope .(workerCount: 2);
		threaded.Step(1.0f / 60.0f);
		Check(report.threading.HasFlag(.BuiltInWorkers) == builtIn && (report.maxWorkers > 0) == builtIn, "threading");

		TestInventory();

		Console.WriteLine(scope $"capabilities: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static void TestShapes(CapabilityReport report)
	{
		PhysicsWorld world = scope .(workerCount: 0);
		world.useWorldBounds = false;
		Rigidbody body = world.AddBody(.Zero, isStatic: true);
		Vector2D[3] points = .(.(0.0f, 0.0f), .(1.0f, 0.0f), .(0.0f, 1.0f));

		Check(report.Supports(ColliderType.Circle) && world.IsShapeValid(body.AddCircleShape(0.5f)), "circle");
		Check(report.Supports(ColliderType.Box) && world.IsShapeValid(body.AddBoxShape(1.0f, 1.0f)), "box");
		Check(report.Supports(ColliderType.Capsule) && world.IsShapeValid(body.AddCapsuleShape(0.5f, 0.2f)), "capsule");
		Check(report.Supports(ColliderType.Polygon) && world.IsShapeValid(body.AddPolygonShape(points)), "polygon");
		Check(report.Supports(ColliderType.Segment) && world.IsShapeValid(body.AddSegmentShape(points[0], points[1])), "segment");
		Check(report.Supports(ColliderType.Chain) && world.IsShapeValid(body.AddChainShape(points)), "chain");
		Check(!report.Supports(ColliderType.None), "none shape");

		for (var type in Enum.GetValues<ColliderType>())
		{
			ColliderDesc desc = ColliderDesc.Polygon(points);
			desc.type = type;
			desc.radius = 0.2f;
			desc.halfLength = 0.5f;
			desc.halfExtents = .(0.5f, 0.5f);
			bool accepted = world.QueryShape(desc, .(0.0f, 5.0f), 0.0f, .(0.0f, -1.0f), 10.0f, default) >= 0;
			Check(accepted == report.CanCast(type), scope $"cast {type}");
		}
	}

	// Every top-level public type in src/ is named in docs/api-stability.md.
	private static void TestInventory()
	{
		String root = Directory.Exists("src") && File.Exists("README.md") ? "" : "../";
		String doc = scope .();
		if (File.ReadAllText(scope $"{root}docs/api-stability.md", doc) case .Err)
		{
			Check(false, "run from the repository root or Example/");
			return;
		}

		int types = 0;
		List<String> pending = scope .() { new String()..AppendF("{}src", root) };
		defer { ClearAndDeleteItems!(pending); }
		for (int next = 0; next < pending.Count; next++)
		{
			for (var entry in Directory.EnumerateDirectories(pending[next]))
				pending.Add(entry.GetFilePath(.. new String()));
			for (var entry in Directory.EnumerateFiles(pending[next], "*.bf"))
			{
				String path = entry.GetFilePath(.. scope .());
				String source = scope .();
				if (File.ReadAllText(path, source) case .Err)
				{
					Check(false, path);
					continue;
				}
				for (var line in source.Split('\n'))
				{
					StringView name = TypeName(line);
					if (name.IsEmpty)
						continue;
					types++;
					Check(doc.Contains(scope $"`{name}`"), scope $"docs/api-stability.md does not classify {name}");
				}
			}
		}
		Check(types > 100, "source scan found the types");
	}

	// Name declared by an unindented `public ... class|struct|enum|interface|typealias` line.
	private static StringView TypeName(StringView line)
	{
		if (!line.StartsWith("public "))
			return default;
		bool isName = false;
		for (var word in line.Split(' '))
		{
			if (isName)
			{
				int end = 0;
				while (end < word.Length && (word[end].IsLetterOrDigit || word[end] == '_'))
					end++;
				return word.Substring(0, end);
			}
			isName = word == "class" || word == "struct" || word == "enum" || word == "interface" || word == "typealias";
		}
		return default;
	}
}
