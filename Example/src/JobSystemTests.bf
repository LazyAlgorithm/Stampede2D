using System;
using System.Collections;
using System.IO;
using System.Threading;
using Stampede2D.Threading;

namespace Example;

// Headless checks for the zero-allocation worker pool.
// Run with `Example --test-jobsystem`; no window is created.
//
// The suite runs 1,000 parallel range dispatches and verifies that every index
// of every dispatch runs exactly once, exercises the inline single-thread
// parity mode, checks explicit worker counts, proves that workers really execute
// range elements concurrently, and verifies that startup/shutdown cycles leave
// no worker threads behind. A coarse resident-memory probe backs the
// "no heap allocation per dispatch" design invariant.
public static class JobSystemTests
{
	private const int32 DispatchCount = 1000;
	private const int32 DispatchRangeCount = 4096;
	private const int32 StartupCycleCount = 10;
	private const int32 AllocationProbeDispatches = 50000;
	private const int32 AllocationProbeRange = 32;
	private const int64 AllocationProbeMaxGrowthPages = 64; // 256 KB

	private static int checks;
	private static int failures;

	// Settled thread count of the process before any pool exists. The Linux
	// kernel can keep a just-joined task visible in /proc for a moment, so every
	// shutdown check polls instead of reading the count once.
	private static int32 baselineThreads;

	private static volatile int parityBodyThreadId;

	public static int Run()
	{
		checks = 0;
		failures = 0;
		baselineThreads = CountProcessThreads();

		Console.WriteLine(scope $"jobsystem test: {Platform.BfpSystem_GetNumLogicalCPUs(null)} logical CPUs, {baselineThreads} baseline threads");

		TestAutomaticWorkerCount();
		TestSingleThreadParity();
		TestExplicitWorkerCounts();
		TestDispatchParticipants();
		TestEmptyAndNegativeRanges();
		TestThousandDispatches();
		TestVariedRangeSizes();
		TestStartupShutdownCycles();
		TestNoPerDispatchAllocation();

		Console.WriteLine(scope $"{checks - failures}/{checks} checks passed ({failures} failures)");
		return failures == 0 ? 0 : 1;
	}

	// The default pool must follow the planned `logical CPUs - 1` rule, spawn
	// exactly that many live OS threads and join all of them on Stop/delete.
	private static void TestAutomaticWorkerCount()
	{
		int32 cpus = Platform.BfpSystem_GetNumLogicalCPUs(null);
#if STAMPEDE_NO_THREADS
		const int32 expectedWorkers = 0;
#else
		int32 expectedWorkers = cpus <= 1 ? 0 : Math.Clamp(cpus - 1, 0, JobSystem.MaxWorkers);
#endif

		Check(JobSystem.ComputeAutomaticWorkerCount() == expectedWorkers,
			scope $"automatic worker count matches this build (cpus {cpus}, expected {expectedWorkers}, got {JobSystem.ComputeAutomaticWorkerCount()})");

		JobSystem jobs = new .();
		Check(jobs.WorkerCount == expectedWorkers, scope $"default JobSystem spawns {expectedWorkers} workers");
		Check(jobs.TotalThreadCount == expectedWorkers + 1, "the calling thread counts toward concurrency");
		Check(jobs.IsRunning, "a new JobSystem is running");

		int32 expectedThreads = baselineThreads + expectedWorkers;
		Check(WaitForThreadCount(expectedThreads, 2000),
			scope $"process has the expected OS thread count ({CountProcessThreads()} seen, expected {expectedThreads})");

		jobs.Stop();
		Check(!jobs.IsRunning, "Stop marks the pool as stopped");
		Check(WaitForThreadCount(baselineThreads, 2000),
			scope $"Stop joins every worker ({CountProcessThreads()} threads left, baseline {baselineThreads})");

		delete jobs;
		Check(WaitForThreadCount(baselineThreads, 2000), "deleting a stopped JobSystem leaks no threads");
	}

	// workerCount 0 is the parity mode: the API still works, ranges run inline on
	// the calling thread and no worker thread is ever created.
	private static void TestSingleThreadParity()
	{
		JobSystem jobs = new .(0);
		Check(jobs.WorkerCount == 0, "workerCount 0 selects single-thread parity mode");
		Check(jobs.TotalThreadCount == 1, "parity mode has exactly the calling thread");
		Check(CountProcessThreads() == baselineThreads, "parity mode spawns no worker threads");

		int32* counts = new int32[257]*;
		defer delete counts;

		parityBodyThreadId = 0;
		RangeVisit visit = .(counts, 257, 0);
		jobs.DispatchRange(0, 257, => ParityVisit, &visit);

		Check(visit.outOfRange == 0 && visit.total == 257, scope $"parity dispatch visits all 257 indices (total {visit.total})");
		Check(parityBodyThreadId == Thread.CurrentThreadId, "parity dispatch runs on the calling thread");

		int32 badIndex;
		int32 badCount;
		Check(AllVisitedOnce(counts, 257, out badIndex, out badCount),
			scope $"parity dispatch visits each index exactly once (first bad {badIndex} x{badCount})");

		jobs.Stop();
		Check(CountProcessThreads() == baselineThreads, "stopping a parity JobSystem leaves no threads behind");
		delete jobs;
	}

	// Explicit worker counts each start, dispatch, join and delete cleanly.
	private static void TestExplicitWorkerCounts()
	{
		int32[5] workerCounts = .(1, 2, 3, 4, 8);
		int32* counts = new int32[600]*;
		defer delete counts;

		bool allCountsOk = true;
		bool allDispatchesOk = true;
		bool allThreadChecksOk = true;
		bool allCleanupsOk = true;
		int32 firstBadCount = -1;

		for (int32 slot = 0; slot < 5; slot++)
		{
			int32 requestedWorkers = workerCounts[slot];
#if STAMPEDE_NO_THREADS
			const int32 expectedWorkers = 0;
#else
			int32 expectedWorkers = requestedWorkers;
#endif
			JobSystem jobs = new .(requestedWorkers);
			if (jobs.WorkerCount != expectedWorkers)
			{
				allCountsOk = false;
				firstBadCount = requestedWorkers;
			}

			if (!WaitForThreadCount(baselineThreads + expectedWorkers, 2000))
				allThreadChecksOk = false;

			int32 count = 97 + slot * 89;
			ClearCounts(counts, count);
			RangeVisit visit = .(counts, count, 0);
			jobs.DispatchRange(0, count, => VisitRange, &visit);

			int32 badIndex = -1;
			int32 badCount = 0;
			if (visit.outOfRange != 0 || visit.total != count || !AllVisitedOnce(counts, count, out badIndex, out badCount))
				allDispatchesOk = false;

			// Around the inline limit and the wake-only-needed-workers limit.
			for (int32 small in int32[5](1, 16, 17, 32, 33))
			{
				ClearCounts(counts, small);
				RangeVisit smallVisit = .(counts, small, 0);
				jobs.DispatchRange(0, small, => VisitRange, &smallVisit);
				if (smallVisit.outOfRange != 0 || smallVisit.total != small || !AllVisitedOnce(counts, small, out badIndex, out badCount))
					allDispatchesOk = false;
			}

			jobs.Stop();
			delete jobs;

			if (!WaitForThreadCount(baselineThreads, 2000))
				allCleanupsOk = false;
		}

		Check(allCountsOk, scope $"explicit worker counts match this build (first mismatched request {firstBadCount})");
		Check(allThreadChecksOk, "each explicit pool spawns exactly its worker count");
		Check(allDispatchesOk, "every explicit pool visits each index exactly once");
		Check(allCleanupsOk, "every explicit pool joins all workers on shutdown");
	}

	// Each participant waits until every expected dispatch thread enters the body.
	private static void TestDispatchParticipants()
	{
		const int32 concurrentWorkers = 3;
		const int32 rangeCount = 256;
#if STAMPEDE_NO_THREADS
		const int32 expectedParticipants = 1;
#else
		const int32 expectedParticipants = concurrentWorkers + 1;
#endif

		JobSystem jobs = new .(concurrentWorkers);
		Check(jobs.TotalThreadCount == expectedParticipants, "rendezvous pool has the expected thread count");

		int* threadIds = new int[rangeCount]*;
		defer delete threadIds;

		RendezvousContext context = .();
		context.threadIds = threadIds;
		context.required = expectedParticipants;
		context.arrived = 0;
		context.timeouts = 0;
		context.deadline = Platform.BfpSystem_GetCPUTick() + Platform.BfpSystem_GetCPUTickFreq() * 2;

		jobs.DispatchRange(0, rangeCount, => RendezvousBody, &context);

		Check(context.timeouts == 0, scope $"all {context.required} threads reached the rendezvous ({context.timeouts} timeouts)");
		Check(context.arrived == rangeCount, scope $"the rendezvous range completed ({context.arrived}/{rangeCount})");

		int32 distinctThreads = CountDistinct(threadIds, rangeCount);
		Check(distinctThreads == expectedParticipants,
			scope $"expected threads execute range elements ({distinctThreads} distinct threads, expected {expectedParticipants})");

		jobs.Stop();
		delete jobs;
		Check(WaitForThreadCount(baselineThreads, 2000), "the rendezvous pool joins all workers on shutdown");
	}

	private static void TestEmptyAndNegativeRanges()
	{
		JobSystem jobs = new .(2);
		int32* counts = new int32[8]*;
		defer delete counts;

		ClearCounts(counts, 8);
		RangeVisit visit = .(counts, 8, 0);
		jobs.DispatchRange(0, 0, => VisitRange, &visit);
		jobs.DispatchRange(0, -5, => VisitRange, &visit);

		Check(visit.total == 0 && visit.outOfRange == 0, "empty and negative ranges call no body elements");
		jobs.Stop();
		delete jobs;
		Check(WaitForThreadCount(baselineThreads, 2000), "the empty-range pool joins all workers on shutdown");
	}

	// The headline check: 1,000 parallel dispatches across [0..N), every index of
	// every dispatch visited exactly once, with no lost wake-ups or deadlocks.
	private static void TestThousandDispatches()
	{
		JobSystem jobs = new .();

		int32* counts = new int32[DispatchRangeCount]*;
		defer delete counts;

		bool allExactlyOnce = true;
		bool allTotalsOk = true;
		int64 totalVisits = 0;
		int32 firstFailureDispatch = -1;
		int32 firstBadIndex = -1;
		int32 firstBadCount = 0;
		int32 firstOutOfRangeDispatch = -1;

		for (int32 dispatch = 0; dispatch < DispatchCount; dispatch++)
		{
			ClearCounts(counts, DispatchRangeCount);
			RangeVisit visit = .(counts, DispatchRangeCount, 0);
			jobs.DispatchRange(0, DispatchRangeCount, => VisitRange, &visit);

			if (visit.outOfRange != 0 && firstOutOfRangeDispatch < 0)
				firstOutOfRangeDispatch = dispatch;
			if (visit.total != DispatchRangeCount)
				allTotalsOk = false;

			if (allExactlyOnce)
			{
				int32 badIndex;
				int32 badCount;
				if (!AllVisitedOnce(counts, DispatchRangeCount, out badIndex, out badCount))
				{
					allExactlyOnce = false;
					firstFailureDispatch = dispatch;
					firstBadIndex = badIndex;
					firstBadCount = badCount;
				}
			}
			totalVisits += visit.total;
		}

		Check(allExactlyOnce, scope $"1,000 dispatches visit every index exactly once (first failure dispatch {firstFailureDispatch}, index {firstBadIndex} x{firstBadCount})");
		Check(allTotalsOk, "every dispatch finishes all of its indices before returning");
		Check(firstOutOfRangeDispatch < 0, scope $"no body call sees an index outside its range (first at dispatch {firstOutOfRangeDispatch})");
		Check(totalVisits == (int64)DispatchCount * DispatchRangeCount,
			scope $"total visits match {DispatchCount} x {DispatchRangeCount} ({totalVisits})");

		jobs.Stop();
		Check(WaitForThreadCount(baselineThreads, 2000), "1,000 dispatches leave no worker threads after Stop");
		delete jobs;
	}

	// Offset ranges with varied (including zero) sizes must still visit every
	// absolute index in [start, start + count) exactly once.
	private static void TestVariedRangeSizes()
	{
		JobSystem jobs = new .(4);
		int32* counts = new int32[1024]*;
		defer delete counts;

		bool allOk = true;
		int32 firstBadDispatch = -1;
		int32 firstBadIndex = -1;

		for (int32 dispatch = 0; dispatch < 1000; dispatch++)
		{
			int32 count = (dispatch * 37) % 513; // includes 0, max 512
			int32 start = (dispatch * 53) % 700;

			ClearCounts(counts, count);
			RangeVisit visit = .(counts, count, start);
			jobs.DispatchRange(start, count, => VisitRange, &visit);

			int32 badIndex = -1;
			int32 badCount = 0;
			if (visit.outOfRange != 0 || visit.total != count || !AllVisitedOnce(counts, count, out badIndex, out badCount))
			{
				if (allOk)
				{
					allOk = false;
					firstBadDispatch = dispatch;
					firstBadIndex = badIndex;
				}
			}
		}

		Check(allOk, scope $"offset and varied-size ranges visit every index exactly once (first failure dispatch {firstBadDispatch}, index {firstBadIndex})");
		jobs.Stop();
		delete jobs;
		Check(WaitForThreadCount(baselineThreads, 2000), "the varied-range pool joins all workers on shutdown");
	}

	// Repeated create/dispatch/destroy cycles must return to the baseline thread
	// count every time, both with an explicit Stop and via `delete` alone.
	private static void TestStartupShutdownCycles()
	{
		int32* counts = new int32[64]*;
		defer delete counts;

		bool allCyclesOk = true;
		int32 leakedCycle = -1;

		for (int32 cycle = 0; cycle < StartupCycleCount; cycle++)
		{
			JobSystem jobs = new .(2);
			ClearCounts(counts, 64);
			RangeVisit visit = .(counts, 64, 0);
			jobs.DispatchRange(0, 64, => VisitRange, &visit);

			if (cycle % 2 == 0)
				jobs.Stop();
			delete jobs;

			if (!WaitForThreadCount(baselineThreads, 2000) && allCyclesOk)
			{
				allCyclesOk = false;
				leakedCycle = cycle;
			}
		}

		Check(allCyclesOk, scope $"startup/shutdown cycles leak no threads (first bad cycle {leakedCycle}, {CountProcessThreads()} threads, baseline {baselineThreads})");
	}

	// Backs the "zero heap allocation per dispatch" invariant with a coarse
	// resident-memory probe: 50,000 dispatches after warm-up must not grow the
	// process by more than 64 pages (256 KB). A delegate, closure, string or box
	// per dispatch would add megabytes over this loop.
	private static void TestNoPerDispatchAllocation()
	{
		JobSystem jobs = new .(4);
		int32* counts = new int32[AllocationProbeRange]*;
		defer delete counts;

		RangeVisit visit = .(counts, AllocationProbeRange, 0);
		for (int32 warmup = 0; warmup < 1000; warmup++)
			jobs.DispatchRange(0, AllocationProbeRange, => VisitRange, &visit);

		int64 pagesBefore = ReadResidentPages();
		for (int32 dispatch = 0; dispatch < AllocationProbeDispatches; dispatch++)
			jobs.DispatchRange(0, AllocationProbeRange, => VisitRange, &visit);
		int64 pagesAfter = ReadResidentPages();

		int64 growth = pagesAfter - pagesBefore;
		bool readable = pagesBefore > 0 && pagesAfter > 0;
		Check(readable && growth <= AllocationProbeMaxGrowthPages,
			scope $"{AllocationProbeDispatches} dispatches do not grow resident memory (growth {growth} pages over {AllocationProbeMaxGrowthPages} allowed)");

		jobs.Stop();
		delete jobs;
		Check(WaitForThreadCount(baselineThreads, 2000), "the allocation probe pool joins all workers on shutdown");
	}

	private struct RangeVisit
	{
		public int32* counts;
		public int32 count;
		public int32 startIndex;
		public int32 outOfRange;
		public int32 total;

		public this(int32* counts, int32 count, int32 startIndex)
		{
			this.counts = counts;
			this.count = count;
			this.startIndex = startIndex;
			this.outOfRange = 0;
			this.total = 0;
		}
	}

	// Counts each absolute index once and rejects indices outside the requested
	// window.
	private static void VisitRange(void* rawContext, int32 index)
	{
		RangeVisit* visit = (RangeVisit*)rawContext;
		int32 local = index - visit.startIndex;
		if (local < 0 || local >= visit.count)
		{
			Interlocked.Increment(ref visit.outOfRange);
			return;
		}

		Interlocked.Increment(ref visit.counts[local]);
		Interlocked.Increment(ref visit.total);
	}

	// Only used by the parity test: records which thread actually ran the body.
	private static void ParityVisit(void* rawContext, int32 index)
	{
		parityBodyThreadId = Thread.CurrentThreadId;
		VisitRange(rawContext, index);
	}

	private struct RendezvousContext
	{
		public int* threadIds;
		public int32 required;
		public volatile int32 arrived;
		public int32 timeouts;
		public int64 deadline;
	}

	// Records the executing thread and blocks until every pool thread has entered
	// the body (or a two second timeout fires). The timeout keeps a broken pool
	// from hanging the test so the failure is reported instead of deadlocking.
	private static void RendezvousBody(void* rawContext, int32 index)
	{
		RendezvousContext* context = (RendezvousContext*)rawContext;
		context.threadIds[index] = Thread.CurrentThreadId;
		Interlocked.Increment(ref context.arrived);
		while (context.arrived < context.required)
		{
			if (Platform.BfpSystem_GetCPUTick() > context.deadline)
			{
				Interlocked.Increment(ref context.timeouts);
				return;
			}
			Thread.Yield();
		}
	}

	private static void ClearCounts(int32* counts, int32 count)
	{
		for (int32 i = 0; i < count; i++)
			counts[i] = 0;
	}

	private static bool AllVisitedOnce(int32* counts, int32 count, out int32 badIndex, out int32 badCount)
	{
		for (int32 i = 0; i < count; i++)
		{
			if (counts[i] != 1)
			{
				badIndex = i;
				badCount = counts[i];
				return false;
			}
		}
		badIndex = -1;
		badCount = 0;
		return true;
	}

	private static int32 CountDistinct(int* values, int32 count)
	{
		int32 distinct = 0;
		for (int32 i = 0; i < count; i++)
		{
			bool seen = false;
			for (int32 j = 0; j < i; j++)
			{
				if (values[j] == values[i])
				{
					seen = true;
					break;
				}
			}
			if (!seen)
				distinct++;
		}
		return distinct;
	}

	// Reads the `Threads:` field of /proc/self/status. Returns -1 if unreadable.
	private static int32 CountProcessThreads()
	{
		List<uint8> data = scope .();
		if (File.ReadAll("/proc/self/status", data) case .Err)
			return -1;

		StringView text = StringView((char8*)data.Ptr, data.Count);
		int32 marker = (int32)text.IndexOf("Threads:");
		if (marker < 0)
			return -1;

		int32 index = marker + 8;
		while (index < text.Length && (text[index] == '\t' || text[index] == ' '))
			index++;

		int32 value = 0;
		while (index < text.Length && text[index] >= '0' && text[index] <= '9')
		{
			value = value * 10 + (int32)(text[index] - '0');
			index++;
		}
		return value;
	}

	// Reads the resident page count from /proc/self/statm (second field).
	private static int64 ReadResidentPages()
	{
		List<uint8> data = scope .();
		if (File.ReadAll("/proc/self/statm", data) case .Err)
			return -1;

		StringView text = StringView((char8*)data.Ptr, data.Count);
		int32 index = 0;
		while (index < text.Length && text[index] != ' ' && text[index] != '\n')
			index++;
		if (index >= text.Length)
			return -1;
		index++; // past the field separator

		int64 pages = 0;
		while (index < text.Length && text[index] >= '0' && text[index] <= '9')
		{
			pages = pages * 10 + (int64)(text[index] - '0');
			index++;
		}
		return pages;
	}

	private static bool WaitForThreadCount(int32 expected, int32 timeoutMs)
	{
		int32 waited = 0;
		while (CountProcessThreads() != expected)
		{
			if (waited >= timeoutMs)
				return false;
			Thread.Sleep(1);
			waited++;
		}
		return true;
	}

	private static void Check(bool condition, String message)
	{
		checks++;
		if (!condition)
		{
			failures++;
			Console.WriteLine(scope $"FAIL: {message}");
		}
	}
}
