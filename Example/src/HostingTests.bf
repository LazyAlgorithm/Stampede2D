using System;
using System.Collections;
using System.Threading;
using Stampede2D;
using Stampede2D.Bodies;
using Stampede2D.Globals;
using Stampede2D.Threading;

namespace Example;

// `Example --test-hosting`: worker counts, host executors and host-owned stepping
// all produce the same hashes. Also built with STAMPEDE_NO_THREADS by
// tools/golden_matrix.sh linux-nothreads.
static class HostingTests
{
	private const int TickCount = 600;
	private const int HashInterval = 50;
	private const int HashCount = TickCount / HashInterval;
	private const int BodyCount = 256;

	private static int checks;
	private static int failures;

	// Single-threaded host scheduler that runs each range backwards.
	private class ReverseExecutor : IJobExecutor
	{
		public int dispatches;

		public int32 ThreadCount => 5;

		public void DispatchRange(int32 start, int32 count, RangeBodyFunc body, void* context)
		{
			dispatches++;
			for (int32 i = count - 1; i >= 0; i--)
				body(context, start + i);
		}
	}

#if !STAMPEDE_NO_THREADS
	// Host scheduler with real concurrency, backed by a pool the host owns.
	private class PoolExecutor : IJobExecutor
	{
		private JobSystem pool = new .(3) ~ delete _;

		public int32 ThreadCount => pool.TotalThreadCount;

		public void DispatchRange(int32 start, int32 count, RangeBodyFunc body, void* context)
		{
			pool.DispatchRange(start, count, body, context);
		}
	}
#endif

	private struct Run
	{
		public PhysicsWorld world;
		public uint64[HashCount] hashes;

		public void StepAll() mut
		{
			for (int tick = 1; tick <= TickCount; tick++)
			{
				world.Step(PhysicsSettings.DeltaTime);
				if (tick % HashInterval == 0)
					hashes[tick / HashInterval - 1] = world.ComputeStateHash();
			}
		}
	}

	public static int Run()
	{
		checks = 0;
		failures = 0;

		Run reference = Simulate(0, null);
		Check(reference.hashes[0] != reference.hashes[HashCount - 1], "the scene moves");

		for (int32 workers in int32[?](1, 2, 7))
			Compare(reference, Simulate(workers, null), scope $"workerCount {workers}");

		ReverseExecutor reverse = scope .();
		Compare(reference, Simulate(0, reverse), "reverse-order host executor");
		Check(reverse.dispatches > TickCount, scope $"the host executor received the dispatches ({reverse.dispatches})");

		// Swapping the executor out and back to a pool mid-run.
		{
			PhysicsWorld world = scope .(2);
			world.SetJobExecutor(reverse);
			Check(world.WorkerCount == reverse.ThreadCount - 1, "an executor sets the thread budget");
			world.SetJobExecutor(null);
			Check(world.WorkerCount == 0, "a null executor selects inline mode");
			world.SetJobExecutor(reverse);
			int before = reverse.dispatches;
			world.SetWorkerCount(reverse.ThreadCount - 1);
			world.AddBody(.(0.0f, 0.0f), mass: 1.0f).AddCircleShape(0.5f, 0.0f, 0.5f);
			world.Step();
			Check(reverse.dispatches == before, "SetWorkerCount replaces an executor of the same size");
		}

#if STAMPEDE_NO_THREADS
		{
			PhysicsWorld world = scope .(7);
			Check(world.WorkerCount == 0, "threads disabled: a requested pool has no workers");
			Check(JobSystem.ComputeAutomaticWorkerCount() == 0, "threads disabled: automatic count is 0");
		}
#else
		PoolExecutor pooled = scope .();
		Compare(reference, Simulate(0, pooled), "threaded host executor");

		for (int32 workers in int32[?](0, 2))
			Compare(reference, SimulateOnThread(workers), scope $"Step() on a non-main thread, workerCount {workers}");

		Compare(reference, SimulateInJob(), "Step() inside a host job");
#endif

		Console.WriteLine(scope $"hosting: {checks - failures}/{checks} checks passed");
		return failures == 0 ? 0 : 1;
	}

	private static void Build(PhysicsWorld world)
	{
		List<Rigidbody> bodies = scope .();
		DeterminismTests.BuildStressScene(world, bodies, BodyCount);
		for (int i = 0; i + 1 < 64; i += 8)
			world.AddDistanceJoint(bodies[i].id, bodies[i + 1].id, bodies[i].position, bodies[i + 1].position);
	}

	private static Run Simulate(int32 workers, IJobExecutor executor)
	{
		PhysicsWorld world = scope .(workers);
		if (executor != null)
			world.SetJobExecutor(executor);
		Build(world);
		Run run = .();
		run.world = world;
		run.StepAll();
		return run;
	}

#if !STAMPEDE_NO_THREADS
	private static Run SimulateOnThread(int32 workers)
	{
		PhysicsWorld world = scope .(workers);
		Build(world);
		Run run = .();
		run.world = world;
		int mainThread = Thread.CurrentThreadId;
		int stepThread = mainThread;
		Thread thread = new Thread(new [&]() =>
			{
				stepThread = Thread.CurrentThreadId;
				run.StepAll();
			});
		thread.Start(false);
		thread.Join();
		delete thread;
		Check(stepThread != mainThread, "the world was stepped on another thread");
		return run;
	}

	private static void StepJob(void* context, int32 index)
	{
		((Run*)context).StepAll();
	}

	private static Run SimulateInJob()
	{
		PhysicsWorld world = scope .(0);
		Build(world);
		Run run = .();
		run.world = world;
		JobSystem hostJobs = scope .(2);
		hostJobs.DispatchRange(0, 1, => StepJob, &run);
		return run;
	}
#endif

	private static void Compare(Run reference, Run run, StringView name)
	{
		int firstMismatch = -1;
		for (int i = 0; i < HashCount; i++)
		{
			if (run.hashes[i] != reference.hashes[i])
			{
				firstMismatch = (i + 1) * HashInterval;
				break;
			}
		}
		Check(firstMismatch < 0, scope $"{name} matches workerCount 0 (first mismatch at tick {firstMismatch})");
	}

	private static void Check(bool condition, StringView message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}
}
