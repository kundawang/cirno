package cirno_test

import (
	"math"
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/zergon321/cirno"
)

// approximatelyEqualPoints reports whether the points coincide
// within a small tolerance.
func approximatelyEqualPoints(one, two cirno.Vector) bool {
	const tolerance = 1e-9

	return math.Abs(one.X-two.X) < tolerance &&
		math.Abs(one.Y-two.Y) < tolerance
}

// approximatelyEqualNormal reports whether the vectors coincide
// within a small tolerance.
func approximatelyEqualNormal(one, two cirno.Vector) bool {
	return approximatelyEqualPoints(one, two)
}

func TestContactManifoldRectangleToCircle(t *testing.T) {
	// The rectangle is 2x2 and centered at the origin. The circle has
	// radius 1 and its center is at (1.5, 0): the circle overlaps the
	// rectangle by exactly 0.5 along the positive X axis.
	rect, err := cirno.NewRectangle(cirno.Zero(), 2, 2, 0)
	assert.Nil(t, err)
	circle, err := cirno.NewCircle(cirno.NewVector(1.5, 0), 1)
	assert.Nil(t, err)

	manifold, err := cirno.ContactManifold(rect, circle)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 0.5, manifold.Depth)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))
	assert.Equal(t, 1.0, manifold.Normal.Magnitude())
	assert.Equal(t, 0.5, manifold.PenetrationDepth())
	assert.Equal(t, []cirno.Vector{manifold.Point}, manifold.ContactPoints())
	assert.False(t, manifold.IsEmpty())

	// The contact point lies in the overlap of the shapes: on the
	// rectangle face at x = 1 and inside the circle.
	assert.True(t, approximatelyEqualPoints(cirno.NewVector(1, 0),
		manifold.Point))
	assert.True(t, rect.ContainsPoint(manifold.Point))
	assert.True(t, circle.ContainsPoint(manifold.Point))

	// Swapping the arguments mirrors the normal and keeps the point and
	// the depth.
	swapped, err := cirno.ContactManifold(circle, rect)
	assert.Nil(t, err)
	assert.NotNil(t, swapped)
	assert.Equal(t, manifold.Depth, swapped.Depth)
	assert.True(t, approximatelyEqualPoints(manifold.Point, swapped.Point))
	assert.True(t, approximatelyEqualNormal(cirno.Left(), swapped.Normal))

	// The typed helper produces the same result.
	manifoldTyped, err := cirno.ContactManifoldRectangleToCircle(rect, circle)
	assert.Nil(t, err)
	assert.Equal(t, manifold.Depth, manifoldTyped.Depth)
	assert.True(t, approximatelyEqualNormal(manifold.Normal, manifoldTyped.Normal))

	// A circle just beyond the overlap doesn't intersect.
	separated, err := cirno.NewCircle(cirno.NewVector(2.5, 0), 1)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(rect, separated)
	assert.Nil(t, err)
	assert.Nil(t, manifold)

	// A circle touching the rectangle intersects with zero depth.
	touching, err := cirno.NewCircle(cirno.NewVector(2, 0), 1)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(rect, touching)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 0.0, manifold.Depth)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))
}

func TestContactManifoldCircleToCircle(t *testing.T) {
	one, err := cirno.NewCircle(cirno.Zero(), 1)
	assert.Nil(t, err)
	other, err := cirno.NewCircle(cirno.NewVector(1.5, 0), 1)
	assert.Nil(t, err)

	manifold, err := cirno.ContactManifold(one, other)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 0.5, manifold.Depth)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))
	assert.True(t, approximatelyEqualPoints(cirno.NewVector(0.75, 0), manifold.Point))

	swapped, err := cirno.ContactManifold(other, one)
	assert.Nil(t, err)
	assert.Equal(t, manifold.Depth, swapped.Depth)
	assert.True(t, approximatelyEqualPoints(manifold.Point, swapped.Point))
	assert.True(t, approximatelyEqualNormal(cirno.Left(), swapped.Normal))

	// Circles that only touch collide with zero depth.
	touching, err := cirno.NewCircle(cirno.NewVector(2, 0), 1)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, touching)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 0.0, manifold.Depth)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))

	// Separated circles produce an explicitly empty result.
	separated, err := cirno.NewCircle(cirno.NewVector(2.5, 0), 1)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, separated)
	assert.Nil(t, err)
	assert.Nil(t, manifold)

	// A circle fully contained in another one must be pushed out of it.
	contained, err := cirno.NewCircle(cirno.NewVector(0.1, 0), 0.2)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, contained)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.InDelta(t, 1.1, manifold.Depth, 1e-9)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))
	// The contact point is the center of the contained circle.
	assert.True(t, approximatelyEqualPoints(contained.Center(), manifold.Point))
	assert.True(t, one.ContainsPoint(manifold.Point))
	assert.True(t, contained.ContainsPoint(manifold.Point))

	// Coincident centers: the direction is undefined, but the result is
	// deterministic and the depth is still the separation distance.
	coincident, err := cirno.NewCircle(cirno.Zero(), 1)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, coincident)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 2.0, manifold.Depth)
	assert.Equal(t, 1.0, manifold.Normal.Magnitude())
	assert.True(t, manifold.Normal.ApproximatelyEqual(cirno.Right()))

	// A contained circle with coincident centers is pushed out in the
	// canonical direction, which is mirrored when the arguments swap.
	big, err := cirno.NewCircle(cirno.Zero(), 2)
	assert.Nil(t, err)
	small, err := cirno.NewCircle(cirno.Zero(), 0.5)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(big, small)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 2.5, manifold.Depth)
	assert.Equal(t, 1.0, manifold.Normal.Magnitude())

	swappedCoincident, err := cirno.ContactManifold(small, big)
	assert.Nil(t, err)
	assert.NotNil(t, swappedCoincident)
	assert.Equal(t, manifold.Depth, swappedCoincident.Depth)
	assert.True(t, approximatelyEqualNormal(
		manifold.Normal.MultiplyByScalar(-1), swappedCoincident.Normal))

	first, err := cirno.ContactManifold(one, coincident)
	assert.Nil(t, err)
	for i := 0; i < 5; i++ {
		repeated, err := cirno.ContactManifold(one, coincident)
		assert.Nil(t, err)
		assert.Equal(t, first.Depth, repeated.Depth)
		assert.True(t, approximatelyEqualPoints(first.Point, repeated.Point))
		assert.True(t, approximatelyEqualNormal(first.Normal, repeated.Normal))
	}
}

// rectangleFrame derives the center, the half extents and the unit axes
// of a rectangle from its vertices, independently of the rectangle
// internals.
func rectangleFrame(rect *cirno.Rectangle) (cirno.Vector, cirno.Vector,
	cirno.Vector, cirno.Vector) {
	vertices := rect.Vertices()
	center := vertices[0].Add(vertices[2]).MultiplyByScalar(0.5)
	edgeX := vertices[2].Subtract(vertices[1])
	edgeY := vertices[1].Subtract(vertices[0])
	xAxis, err := edgeX.Normalize()
	if err != nil {
		panic(err)
	}
	yAxis, err := edgeY.Normalize()
	if err != nil {
		panic(err)
	}

	return center, cirno.NewVector(edgeX.Magnitude()/2.0,
		edgeY.Magnitude()/2.0), xAxis, yAxis
}

func TestContactManifoldRotatedRectangleToRectangle(t *testing.T) {
	one, err := cirno.NewRectangle(cirno.Zero(), 4, 2, 0)
	assert.Nil(t, err)
	other, err := cirno.NewRectangle(cirno.NewVector(2.5, 0.5), 2, 2, 30)
	assert.Nil(t, err)

	manifold, err := cirno.ContactManifold(one, other)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)

	// Independent computation of the separating axis overlaps from the
	// rectangle vertices.
	oneCenter, oneExtents, oneX, oneY := rectangleFrame(one)
	otherCenter, otherExtents, otherX, otherY := rectangleFrame(other)
	delta := otherCenter.Subtract(oneCenter)
	axes := []cirno.Vector{oneX, oneY, otherX, otherY}
	projectedRadius := func(extents, xAxis, yAxis, axis cirno.Vector) float64 {
		return math.Abs(cirno.Dot(xAxis, axis))*extents.X +
			math.Abs(cirno.Dot(yAxis, axis))*extents.Y
	}
	minOverlap := math.Inf(1)
	var minAxis cirno.Vector

	for _, axis := range axes {
		overlap := projectedRadius(oneExtents, oneX, oneY, axis) +
			projectedRadius(otherExtents, otherX, otherY, axis) -
			math.Abs(cirno.Dot(delta, axis))

		if overlap < minOverlap {
			minOverlap = overlap
			minAxis = axis
		}
	}

	assert.InDelta(t, minOverlap, manifold.Depth, 1e-9)
	assert.Equal(t, 1.0, manifold.Normal.Magnitude())
	// The normal must be parallel to the independent minimal axis.
	assert.InDelta(t, 1.0, math.Abs(cirno.Dot(minAxis, manifold.Normal)), 1e-9)
	// The normal must point from the first rectangle to the second one.
	assert.True(t, cirno.Dot(delta, manifold.Normal) > 0)

	// Translating the second rectangle by the reported depth along the
	// reported normal must remove the overlap (the library counts the
	// resulting mere touch as a collision, so a tiny extra step is
	// used to check that no overlap remains).
	other.Move(manifold.Normal.MultiplyByScalar(manifold.Depth + 1e-6))
	collides, err := cirno.ResolveCollision(one, other, false)
	assert.Nil(t, err)
	assert.False(t, collides)
	other.Move(manifold.Normal.MultiplyByScalar(-(manifold.Depth + 1e-6)))
	collides, err = cirno.ResolveCollision(one, other, false)
	assert.Nil(t, err)
	assert.True(t, collides)

	// Swapping the arguments mirrors the normal and keeps the depth.
	swapped, err := cirno.ContactManifold(other, one)
	assert.Nil(t, err)
	assert.InDelta(t, manifold.Depth, swapped.Depth, 1e-9)
	assert.True(t, approximatelyEqualNormal(
		manifold.Normal.MultiplyByScalar(-1), swapped.Normal))

	// Repeated queries are deterministic.
	for i := 0; i < 5; i++ {
		repeated, err := cirno.ContactManifold(one, other)
		assert.Nil(t, err)
		assert.Equal(t, manifold.Depth, repeated.Depth)
		assert.True(t, approximatelyEqualPoints(manifold.Point, repeated.Point))
		assert.True(t, approximatelyEqualNormal(manifold.Normal, repeated.Normal))
	}
}

func TestContactManifoldRotatedRectangleToCircle(t *testing.T) {
	angle := 30.0
	rect, err := cirno.NewRectangle(cirno.NewVector(2, 1), 4, 2, angle)
	assert.Nil(t, err)

	// Place the circle beyond the middle of the rectangle's local +X
	// face, so the expected depth is known from the projection onto the
	// rotated face normal.
	localOffset := cirno.NewVector(2+0.75, 0)
	worldOffset := localOffset.Rotate(angle)
	circle, err := cirno.NewCircle(rect.Center().Add(worldOffset), 1)
	assert.Nil(t, err)

	manifold, err := cirno.ContactManifold(rect, circle)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)

	// Independent computation: the outward normal of the local +X face
	// and the distance from the circle center to that face.
	expectedNormal := cirno.Right().Rotate(angle)
	distanceToFace := cirno.Dot(circle.Center().Subtract(rect.Center()),
		expectedNormal) - 2.0
	assert.InDelta(t, 1.0-distanceToFace, manifold.Depth, 1e-9)
	assert.InDelta(t, 0.0, cirno.Cross(expectedNormal, manifold.Normal), 1e-9)
	assert.True(t, cirno.Dot(expectedNormal, manifold.Normal) > 0)

	swapped, err := cirno.ContactManifold(circle, rect)
	assert.Nil(t, err)
	assert.NotNil(t, swapped)
	assert.InDelta(t, manifold.Depth, swapped.Depth, 1e-9)
	assert.True(t, approximatelyEqualNormal(
		manifold.Normal.MultiplyByScalar(-1), swapped.Normal))
	assert.True(t, approximatelyEqualPoints(manifold.Point, swapped.Point))
}

func TestContactManifoldRectangleToRectangleAxes(t *testing.T) {
	one, err := cirno.NewRectangle(cirno.Zero(), 2, 2, 0)
	assert.Nil(t, err)
	other, err := cirno.NewRectangle(cirno.NewVector(1.5, 0), 2, 2, 0)
	assert.Nil(t, err)

	manifold, err := cirno.ContactManifold(one, other)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 0.5, manifold.Depth)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))
	// The contact point is the center of the overlapping region,
	// x in [0.5, 1], y in [-1, 1].
	assert.True(t, approximatelyEqualPoints(cirno.NewVector(0.75, 0), manifold.Point))

	// Touching rectangles produce a zero depth manifold.
	touching, err := cirno.NewRectangle(cirno.NewVector(2, 0), 2, 2, 0)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, touching)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 0.0, manifold.Depth)
	assert.True(t, approximatelyEqualNormal(cirno.Right(), manifold.Normal))

	// Separated rectangles produce an explicitly empty result.
	separated, err := cirno.NewRectangle(cirno.NewVector(2.5, 0), 2, 2, 0)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, separated)
	assert.Nil(t, err)
	assert.Nil(t, manifold)

	// A contained rectangle must be pushed out along the shallowest
	// direction.
	contained, err := cirno.NewRectangle(cirno.Zero(), 0.5, 0.5, 0)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, contained)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.InDelta(t, 1.25, manifold.Depth, 1e-9)
	assert.Equal(t, 1.0, manifold.Normal.Magnitude())
	assert.True(t, one.ContainsPoint(manifold.Point))
	assert.True(t, contained.ContainsPoint(manifold.Point))

	// Coincident centers produce a deterministic result.
	coincident, err := cirno.NewRectangle(cirno.Zero(), 2, 2, 0)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(one, coincident)
	assert.Nil(t, err)
	assert.NotNil(t, manifold)
	assert.Equal(t, 2.0, manifold.Depth)
	assert.Equal(t, 1.0, manifold.Normal.Magnitude())
}

func TestContactManifoldSwapSymmetry(t *testing.T) {
	const tolerance = 1e-9

	rectangles := make([]*cirno.Rectangle, 0)
	angles := []float64{0, 15, 30, 45, 60, 85}
	positions := []cirno.Vector{
		cirno.Zero(),
		cirno.NewVector(0.5, 0.2),
		cirno.NewVector(1.2, 0.4),
		cirno.NewVector(-0.8, 1.1),
		cirno.NewVector(2.4, -0.3),
	}

	for _, angle := range angles {
		for _, position := range positions {
			rect, err := cirno.NewRectangle(position, 2, 1.5, angle)
			assert.Nil(t, err)
			rectangles = append(rectangles, rect)
		}
	}

	circles := make([]*cirno.Circle, 0)
	circlePositions := []cirno.Vector{
		cirno.Zero(),
		cirno.NewVector(0.7, 0.1),
		cirno.NewVector(1.4, -0.6),
		cirno.NewVector(-1.1, 0.9),
		cirno.NewVector(2.6, 0.0),
	}

	for _, position := range circlePositions {
		circle, err := cirno.NewCircle(position, 0.8)
		assert.Nil(t, err)
		circles = append(circles, circle)
	}

	checkPair := func(one, other cirno.Shape) {
		manifold, err := cirno.ContactManifold(one, other)
		assert.Nil(t, err)
		swapped, err := cirno.ContactManifold(other, one)
		assert.Nil(t, err)

		if manifold == nil || swapped == nil {
			assert.Equal(t, manifold == nil, swapped == nil)

			return
		}

		assert.InDelta(t, manifold.Depth, swapped.Depth, tolerance)
		assert.InDelta(t, 1.0, manifold.Normal.Magnitude(), tolerance)
		assert.True(t, approximatelyEqualNormal(
			manifold.Normal.MultiplyByScalar(-1), swapped.Normal))
		assert.True(t, approximatelyEqualPoints(manifold.Point, swapped.Point))

		// The collision predicate must agree with the manifold.
		collides, err := cirno.ResolveCollision(one, other, false)
		assert.Nil(t, err)
		assert.True(t, collides)
	}

	for i, one := range rectangles {
		for j, other := range rectangles {
			if i >= j && one.Center() == other.Center() &&
				one.Angle() == other.Angle() {
				// Skip the degenerate coincident pair: the normal
				// direction is arbitrary and isn't mirrored on swap.
				continue
			}

			checkPair(one, other)
		}

		for _, circle := range circles {
			checkPair(one, circle)
			checkPair(circle, one)
		}
	}

	for i, one := range circles {
		for j, other := range circles {
			if i >= j {
				continue
			}

			checkPair(one, other)
		}
	}
}

func TestContactManifoldCompatibility(t *testing.T) {
	rect, err := cirno.NewRectangle(cirno.Zero(), 2, 2, 0)
	assert.Nil(t, err)
	circle, err := cirno.NewCircle(cirno.NewVector(1.5, 0), 1)
	assert.Nil(t, err)
	separated, err := cirno.NewCircle(cirno.NewVector(3.5, 0), 1)
	assert.Nil(t, err)

	// The manifold agrees with the collision detection.
	collides, err := cirno.ResolveCollision(rect, circle, false)
	assert.Nil(t, err)
	manifold, err := cirno.ContactManifold(rect, circle)
	assert.Nil(t, err)
	assert.Equal(t, collides, manifold != nil)

	collides, err = cirno.ResolveCollision(rect, separated, false)
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(rect, separated)
	assert.Nil(t, err)
	assert.Equal(t, collides, manifold != nil)

	// The existing contact API is unchanged.
	contacts, err := cirno.Contact(circle, rect)
	assert.Nil(t, err)
	assert.True(t, len(contacts) > 0)

	// The existing normal API is unchanged.
	normal, err := circle.NormalToRectangle(rect)
	assert.Nil(t, err)
	assert.Equal(t, 1.0, normal.Magnitude())

	// Lines are not supported by the manifold query yet.
	line, err := cirno.NewLine(cirno.Zero(), cirno.NewVector(4, 0))
	assert.Nil(t, err)
	manifold, err = cirno.ContactManifold(line, circle)
	assert.NotNil(t, err)
	assert.Nil(t, manifold)

	// Nil shapes are rejected.
	manifold, err = cirno.ContactManifold(nil, circle)
	assert.NotNil(t, err)
	assert.Nil(t, manifold)
}
