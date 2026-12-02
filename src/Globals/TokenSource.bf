using System.Threading;

namespace Stampede2D.Globals;

// Process-wide monotonic nonzero uint32 source for body/joint/collider tokens.
// Shared by every world, so a token from another world never matches here.
// shortcut: wraps after 4 billion tokens, widen to uint64 if that can happen.
public static class TokenSource
{
	private static int32 counter;

	public static uint32 Next()
	{
		uint32 token = (uint32)Interlocked.Increment(ref counter);
		return token != 0 ? token : (uint32)Interlocked.Increment(ref counter);
	}
}
