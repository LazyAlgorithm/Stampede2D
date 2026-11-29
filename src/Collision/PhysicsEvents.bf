using System;
using System.Collections;
using _2DPhysics.Bodies;

namespace _2DPhysics.Collision;

// One solid contact resolved during the tick. Sensors are reported through
// SensorEvent instead, so consumers can apply gameplay effects without ever
// touching the solver. The manifold normal points from bodyB toward bodyA.
public struct ContactEvent
{
	public uint64 pairKey;
	public uint64 subKey;
	public BodyId bodyA;
	public BodyId bodyB;
	public nVector2 normal;
	public nVector2 point;
	public float penetration;
	public int pointCount;
	public uint32 color;
}

// One sensor overlap observed during the tick. A sensor pair is narrowphased
// like any other pair but never receives a velocity or position impulse, so the
// event buffer is the only observable result of the overlap.
public struct SensorEvent
{
	public uint64 pairKey;
	public uint64 subKey;
	public BodyId sensorBody;
	public BodyId otherBody;
	public nVector2 normal;
	public nVector2 point;
	public uint32 color;
}

// Reusable per-tick event lists owned by PhysicsWorld. Clear() keeps the
// capacity of both lists, so a steady-state Step() fills them without allocating.
public class PhysicsEventBuffer
{
	public List<ContactEvent> contactEvents = new .() ~ delete _;
	public List<SensorEvent> sensorEvents = new .() ~ delete _;

	public void Clear()
	{
		contactEvents.Clear();
		sensorEvents.Clear();
	}

	public void AddContact(ContactManifold manifold)
	{
		if (manifold.pointCount <= 0)
			return;

		int deepest = 0;
		for (int i = 1; i < manifold.pointCount; i++)
		{
			if (manifold.points[i].penetration > manifold.points[deepest].penetration)
				deepest = i;
		}

		ContactEvent contactEvent = .();
		contactEvent.pairKey = manifold.pairKey;
		contactEvent.subKey = manifold.subKey;
		contactEvent.bodyA = manifold.bodyA;
		contactEvent.bodyB = manifold.bodyB;
		contactEvent.normal = manifold.normal;
		contactEvent.point = manifold.points[deepest].position;
		contactEvent.penetration = manifold.points[deepest].penetration;
		contactEvent.pointCount = manifold.pointCount;
		contactEvent.color = manifold.color;
		contactEvents.Add(contactEvent);
	}

	public void AddSensor(ContactManifold manifold, BodyId sensorBody, BodyId otherBody)
	{
		if (manifold.pointCount <= 0)
			return;

		int deepest = 0;
		for (int i = 1; i < manifold.pointCount; i++)
		{
			if (manifold.points[i].penetration > manifold.points[deepest].penetration)
				deepest = i;
		}

		SensorEvent sensorEvent = .();
		sensorEvent.pairKey = manifold.pairKey;
		sensorEvent.subKey = manifold.subKey;
		sensorEvent.sensorBody = sensorBody;
		sensorEvent.otherBody = otherBody;
		sensorEvent.normal = manifold.normal;
		sensorEvent.point = manifold.points[deepest].position;
		sensorEvent.color = manifold.color;
		sensorEvents.Add(sensorEvent);
	}

	// Sum of the reusable list capacities, used by the zero-allocation check.
	public int GetBufferCapacity()
	{
		return contactEvents.Capacity + sensorEvents.Capacity;
	}
}
