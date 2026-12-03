using System;
using System.Collections;
using Stampede2D.Bodies;
using Stampede2D.Colliders;
using Stampede2D.Collision;
using Stampede2D.Globals;

namespace Stampede2D;

// Continuous collision. Runs once per step after the position solver: each moving
// dynamic body's start-to-end translation is swept (at its start orientation) by
// conservative advancement and cut at the first time of impact, leaving it
// slightly overlapping so the next tick's discrete phase sees the contact.
// Velocities are untouched, so no energy is added; the rest of that tick's travel
// and turn is dropped.
//
// Minimum guarantee:
//  - Always (flag or not): the translation of a dynamic body cannot carry it
//    through a solid collider of a static or kinematic body (one-sided segments
//    and chains: from the front only).
//  - With the flag on either body: the same between two dynamic bodies, judged
//    on their straight-line motions of this tick (one pass: a body cut short by
//    a wall is not re-tested against dynamic bodies).
// Sensors never cut travel (see PairEvents.bf for pass-through events).
// With fixedOnlyAutomaticCcd set, the first rule covers static colliders only; a
// kinematic or dynamic partner is swept only when exactly one of the pair is a
// bullet (a flagged dynamic body), so never bullet against bullet.
// Not covered: step-motion (target driven) bodies as movers, tunnelling
// caused by rotation alone (not swept), and a shape whose centre is already past
// a surface. Motion under half the shape's half-thickness per tick is not swept;
// it cannot carry the centre across.
//
// Serial and in slot order, so it is independent of the worker count.
extension PhysicsWorld
{
	// shortcut: an unconverged sweep stops the body where it got to (safe, but
	// it loses travel); raise this if fast grazing motion looks sticky.
	private const int MaxToiIterations = 32;

	private struct CcdBody
	{
		public Vector2D start;
		public float startRotation;
		public Vector2D move;
		public float toi;
		// Kinematic partner's motion at the impact, ridden for the rest of the tick.
		public Vector2D carry;
		public bool hitStatic;
	}

	private List<CcdBody> ccdBodies = new .() ~ delete _;
	private List<int> ccdCandidates = new .() ~ delete _;

	// Rapier-style (Tallow) CCD rules, see the top of this file. Off by default.
	// Saved by SaveState.
	public bool fixedOnlyAutomaticCcd;

	public bool SetContinuous(BodyId id, bool continuous)
	{
		using (syncMonitor.Enter())
		{
			if (!storage.IsValid(id))
				return false;
			int i = (int)id.index;
			storage.flags[i] = continuous ? (storage.flags[i] | .Continuous) : (BodyFlags)((uint8)storage.flags[i] & ~(uint8)BodyFlags.Continuous);
			return true;
		}
	}

	// False for a stale handle.
	public bool IsContinuous(BodyId id)
	{
		using (syncMonitor.Enter())
			return storage.IsValid(id) && storage.flags[(int)id.index].HasFlag(.Continuous);
	}

	// Poses before position integration; contacts were detected on these.
	private void CaptureContinuousStart(int count)
	{
		ccdBodies.Resize(count);
		for (int i = 0; i < count; i++)
		{
			CcdBody body = default;
			body.start = storage.positions[i];
			body.startRotation = storage.rotations[i];
			body.toi = 1.0f;
			ccdBodies[i] = body;
		}
	}

	private bool IsCcdMover(int index)
	{
		return IsAwakeDynamic(index) && !storage.hasTargets[index]
			&& !storage.flags[index].HasFlag(.OutOfWorld) && storage.colliderTypes[index] != .None;
	}

	private void SolveContinuous()
	{
		int count = ccdBodies.Count;
		float maxKinematicMove = 0.0f;
		float maxDynamicMove = 0.0f;
		bool anyContinuous = false;
		for (int i = 0; i < count; i++)
		{
			if (!storage.active[i])
				continue;
			var body = ref ccdBodies[i];
			body.move = storage.positions[i] - body.start;
			anyContinuous |= storage.flags[i].HasFlag(.Continuous);
			if (storage.motions[i] == .Kinematic)
				maxKinematicMove = Math.Max(maxKinematicMove, body.move.Length);
			else if (storage.motions[i] == .Dynamic)
				maxDynamicMove = Math.Max(maxDynamicMove, body.move.Length);
		}

		float reach = maxKinematicMove + (anyContinuous ? maxDynamicMove : 0.0f);
		bool treeSynced = broadphaseKind == .Tree;
		for (int i = 0; i < count; i++)
		{
			if (!IsCcdMover(i))
				continue;

			float halfWidth = float.MaxValue;
			ConvexProxy proxy = default;
			for (int shape = shapes.GetFirstShapeIndex(i); shape >= 0; shape = shapes.GetNextShapeIndex(shape))
				halfWidth = Math.Min(halfWidth, HalfWidth(shape, ref proxy));

			// Too slow to get past any centre line: the discrete phase handles it.
			if (ccdBodies[i].move.Length + reach <= halfWidth * 0.5f)
				continue;

			// Under SAP the tree is only synced on demand. Bounds are still
			// those of the start poses.
			if (!treeSynced)
			{
				treeBroadphase.Sync(storage);
				treeSynced = true;
			}

			AABB bounds = storage.bodyAABBs[i];
			Vector2D move = ccdBodies[i].move;
			AABB swept = bounds.Combined(.(bounds.min + move, bounds.max + move)).Expanded(reach);
			treeBroadphase.QueryAABB(swept, ccdCandidates);
			for (int other in ccdCandidates)
				SweepBodyPair(i, other);
		}


		for (int i = 0; i < count; i++)
		{
			if (!IsCcdMover(i))
				continue;
			CcdBody body = ccdBodies[i];
			if (body.toi >= 1.0f)
				continue;

			// The pivot travels straight, not the origin: interpolate it and turn about it.
			Vector2D endOffset = storage.ComOffset(i);
			float endRotation = storage.rotations[i];
			storage.rotations[i] = body.startRotation;
			Vector2D startOffset = storage.ComOffset(i);
			storage.rotations[i] = body.startRotation + (endRotation - body.startRotation) * body.toi;
			storage.positions[i] = body.start + body.move * body.toi
				+ (endOffset - startOffset) * body.toi + startOffset - storage.ComOffset(i);
			if (!body.hitStatic)
				storage.positions[i] += body.carry * (1.0f - body.toi);
		}

		EmitSweptSensors();
	}

	private void SweepBodyPair(int indexA, int indexB)
	{
		if (indexA == indexB || storage.flags[indexB].HasFlag(.OutOfWorld))
			return;

		bool dynamicB = storage.motions[indexB] == .Dynamic && !storage.flags[indexB].HasFlag(.IsStatic);
		bool bulletA = storage.flags[indexA].HasFlag(.Continuous);
		bool bulletB = storage.flags[indexB].HasFlag(.Continuous);
		if (fixedOnlyAutomaticCcd)
		{
			if (!storage.flags[indexB].HasFlag(.IsStatic) && bulletA == (dynamicB && bulletB))
				return;
		}
		else if (dynamicB && !bulletA && !bulletB)
			return;
		if (joints.SuppressesContact(indexA, indexB))
			return;

		ConvexProxy extent = default;
		for (int shapeA = shapes.GetFirstShapeIndex(indexA); shapeA >= 0; shapeA = shapes.GetNextShapeIndex(shapeA))
		{
			float halfWidthA = HalfWidth(shapeA, ref extent);

			for (int shapeB = shapes.GetFirstShapeIndex(indexB); shapeB >= 0; shapeB = shapes.GetNextShapeIndex(shapeB))
			{
				if (!shapes.metas[shapeA].filter.Normalized.ShouldCollide(shapes.metas[shapeB].filter.Normalized))
					continue;

				CcdBody a = ccdBodies[indexA];
				CcdBody b = ccdBodies[indexB];
				float thinnest = dynamicB ? Math.Min(halfWidthA, HalfWidth(shapeB, ref extent)) : halfWidthA;
				if ((a.move - b.move).Length <= thinnest * 0.5f)
					continue;

				if (shapes.metas[shapeA].isSensor || shapes.metas[shapeB].isSensor)
				{
					SweepSensorPair(indexA, shapeA, indexB, shapeB, halfWidthA);
					continue;
				}

				for (int partA = 0; partA < PartCount(shapeA); partA++)
				{
					for (int partB = 0; partB < PartCount(shapeB); partB++)
					{
						float time;
						if (!TimeOfImpact(shapeA, partA, a, shapeB, partB, b, halfWidthA, out time)
							|| !SweepStops(indexA, shapeA, partA, indexB, shapeB, partB, time))
							continue;

						if (time < ccdBodies[indexA].toi)
						{
							ccdBodies[indexA].toi = time;
							ccdBodies[indexA].carry = storage.motions[indexB] == .Kinematic ? b.move : .Zero;
						}
						ccdBodies[indexA].hitStatic |= storage.flags[indexB].HasFlag(.IsStatic);
						// Ignored for bodies that are not movers.
						if (dynamicB)
							ccdBodies[indexB].toi = Math.Min(ccdBodies[indexB].toi, time);
					}
				}
			}
		}
	}

	// Smallest half-thickness, never below LinearSlop.
	private float HalfWidth(int shapeIndex, ref ConvexProxy proxy)
	{
		Vector2D front;
		BuildShapeProxyAt(shapeIndex, 0, .Zero, 0.0f, ref proxy, out front);

		float inner = 0.0f;
		if (proxy.count > 2)
		{
			Vector2D centre = Centroid(proxy);
			inner = float.MaxValue;
			for (int i = 0; i < proxy.count; i++)
			{
				Vector2D edge = proxy.points[(i + 1) % proxy.count] - proxy.points[i];
				inner = Math.Min(inner, Math.Abs(Vector2D.Cross(edge.Normalized, centre - proxy.points[i])));
			}
		}
		return Math.Max(inner + proxy.radius, PhysicsSettings.LinearSlop);
	}

	private static Vector2D Centroid(ConvexProxy proxy)
	{
		Vector2D sum = .Zero;
		for (int i = 0; i < proxy.count; i++)
			sum += proxy.points[i];
		return sum / (float)proxy.count;
	}

	// Conservative advancement over t in [0, 1). Impact means the separation fell
	// slightly below zero (or below where it started, for already touching pairs).
	// A pair already overlapping by half of A's thickness sweeps only A's centre
	// point, so it can slide and leave but not cross.
	// shortcut: while that centre keeps approaching, the whole tick's travel is
	// dropped, tangential part included; slide instead if bodies ever look stuck.
	private bool TimeOfImpact(int shapeA, int partA, CcdBody a, int shapeB, int partB, CcdBody b,
		float halfWidth, out float time)
	{
		time = 0.0f;
		Vector2D relative = a.move - b.move;
		ConvexProxy proxyA = default;
		ConvexProxy proxyB = default;
		Vector2D frontA, frontB;
		BuildShapeProxyAt(shapeA, partA, .Zero, a.startRotation, ref proxyA, out frontA);
		BuildShapeProxyAt(shapeB, partB, b.start - a.start, b.startRotation, ref proxyB, out frontB);
		// One-sided geometry lets motion from behind through.
		if ((frontB != .Zero && Vector2D.Dot(relative, frontB) >= 0.0f)
			|| (frontA != .Zero && Vector2D.Dot(relative, frontA) <= 0.0f))
			return false;

		ProxyDistance contact = ConvexDistance.Compute(&proxyA, .Zero, &proxyB);
		float allowance = Math.Min(PhysicsSettings.LinearSlop * 2.0f, halfWidth * 0.25f);
		float target = Math.Min(contact.distance, 0.0f) - allowance;
		if (target < -halfWidth * 0.5f)
		{
			Vector2D centre = Centroid(proxyA);
			proxyA.count = 0;
			proxyA.radius = 0.0f;
			proxyA.Add(centre);
			contact = ConvexDistance.Compute(&proxyA, .Zero, &proxyB);
			target = 0.0f;
		}

		float t = 0.0f;
		for (int iteration = 0; iteration < MaxToiIterations; iteration++)
		{
			// Signed distance is convex under translation, so this step cannot
			// pass the first time it reaches the target.
			float closing = -Vector2D.Dot(relative, contact.normal);
			if (closing <= 0.0f)
				return false;
			if (contact.distance <= target + TouchTolerance)
			{
				time = t;
				return true;
			}
			t += (contact.distance - target) / closing;
			if (!(t < 1.0f))
				return false;
			contact = ConvexDistance.Compute(&proxyA, relative * t, &proxyB);
		}
		time = t;
		return true;
	}
}
