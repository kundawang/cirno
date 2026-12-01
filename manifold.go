package cirno

import (
	"fmt"
	"math"
)

// manifoldTolerance is the relative tolerance used for the geometric
// comparisons in contact manifold construction. It is much smaller than
// Epsilon because the manifold works with exact geometric quantities
// rather than with the coarse game tolerance.
const manifoldTolerance float64 = 1e-9

// Manifold describes a two-dimensional contact between two shapes in a
// form suitable for collision response.
//
// Normal is the unit normal pointing from the first shape towards the
// second one: moving the second shape along it by Depth (or the first
// shape against it by Depth) removes the overlap. Depth is the
// non-negative penetration depth along Normal. Point lies in the
// overlap of the shapes: it is the centroid of the overlapping region
// for face-to-face contacts and the closest surface point or the
// contained shape's center otherwise.
type Manifold struct {
	// Point is a contact point lying in the overlap of the shapes.
	Point Vector
	// Normal is the unit normal pointing from the first shape
	// towards the second one.
	Normal Vector
	// Depth is the non-negative penetration depth along Normal.
	Depth float64
}

// PenetrationDepth returns the non-negative penetration depth along
// the manifold normal.
func (m Manifold) PenetrationDepth() float64 {
	return m.Depth
}

// ContactPoints returns the contact points of the manifold. The contact
// manifold always reports a single point.
func (m Manifold) ContactPoints() []Vector {
	return []Vector{m.Point}
}

// IsEmpty reports whether the manifold describes no contact. It is also
// safe to call on a nil manifold pointer.
func (m *Manifold) IsEmpty() bool {
	return m == nil
}

// ContactManifold returns the two-dimensional contact manifold of two
// shapes: the contact point, the unit normal from the first shape to the
// second one and the non-negative penetration depth.
//
// The query is defined for circle-circle, circle-rectangle and
// rectangle-rectangle pairs (the rectangles may be rotated arbitrarily,
// and the order of the arguments doesn't matter). For any other pair it
// returns an error.
//
// If the shapes don't overlap, the returned manifold is nil and the
// error is nil as well, so the result is explicitly empty. Shapes that
// only touch produce a manifold with zero depth, matching the collision
// detection functions. The query is deterministic: the same shapes
// always produce the same result. For any geometry that can tell the
// shapes apart, swapping the argument order keeps the point and the
// depth and mirrors the normal. Only for indistinguishable coincident
// shapes (two equal circles or two equal rectangles at the same center)
// no direction is defined; a stable canonical normal is reported there
// instead of NaN.
//
// The query is optional and doesn't change the behavior of Contact,
// NormalTo or the collision detection functions.
func ContactManifold(one, other Shape) (*Manifold, error) {
	if one == nil {
		return nil, fmt.Errorf("the first shape is nil")
	}

	if other == nil {
		return nil, fmt.Errorf("the second shape is nil")
	}

	switch first := one.(type) {
	case *Circle:
		switch second := other.(type) {
		case *Circle:
			return ContactManifoldCircleToCircle(first, second)

		case *Rectangle:
			return ContactManifoldCircleToRectangle(first, second)
		}

	case *Rectangle:
		switch second := other.(type) {
		case *Circle:
			return ContactManifoldRectangleToCircle(first, second)

		case *Rectangle:
			return ContactManifoldRectangleToRectangle(first, second)
		}
	}

	return nil, fmt.Errorf(
		"the contact manifold is undefined for shapes '%s' and '%s'",
		one.TypeName(), other.TypeName())
}

// ContactManifoldCircleToCircle returns the contact manifold of two
// circles (the normal points from the first circle to the second one),
// or nil if they don't overlap.
func ContactManifoldCircleToCircle(one, other *Circle) (*Manifold, error) {
	if one == nil {
		return nil, fmt.Errorf("the first circle is nil")
	}

	if other == nil {
		return nil, fmt.Errorf("the second circle is nil")
	}

	return manifoldCircleToCircle(one, other)
}

// ContactManifoldCircleToRectangle returns the contact manifold of a
// circle and a rectangle (the normal points from the circle to the
// rectangle), or nil if they don't overlap.
func ContactManifoldCircleToRectangle(circle *Circle, rect *Rectangle) (*Manifold, error) {
	if circle == nil {
		return nil, fmt.Errorf("the circle is nil")
	}

	if rect == nil {
		return nil, fmt.Errorf("the rectangle is nil")
	}

	return manifoldCircleToRectangle(circle, rect)
}

// ContactManifoldRectangleToCircle returns the contact manifold of a
// rectangle and a circle (the normal points from the rectangle to the
// circle), or nil if they don't overlap.
func ContactManifoldRectangleToCircle(rect *Rectangle, circle *Circle) (*Manifold, error) {
	if rect == nil {
		return nil, fmt.Errorf("the rectangle is nil")
	}

	if circle == nil {
		return nil, fmt.Errorf("the circle is nil")
	}

	return manifoldRectangleToCircle(rect, circle)
}

// ContactManifoldRectangleToRectangle returns the contact manifold of
// two rectangles (the normal points from the first rectangle to the
// second one), or nil if they don't overlap.
func ContactManifoldRectangleToRectangle(one, other *Rectangle) (*Manifold, error) {
	if one == nil {
		return nil, fmt.Errorf("the first rectangle is nil")
	}

	if other == nil {
		return nil, fmt.Errorf("the second rectangle is nil")
	}

	return manifoldRectangleToRectangle(one, other)
}

// manifoldCircleToCircle returns the contact manifold of two circles.
// The normal points from the first circle to the second one.
func manifoldCircleToCircle(one, other *Circle) (*Manifold, error) {
	delta := other.center.Subtract(one.center)
	distance := delta.Magnitude()
	radiiSum := one.radius + other.radius
	tolerance := manifoldTolerance * (1.0 + distance + radiiSum)

	// The circles don't overlap. The comparison is exactly the one used
	// by CollisionCircleToCircle, so touching circles still intersect
	// and the empty manifold agrees with the collision verdict.
	if delta.SquaredMagnitude() > radiiSum*radiiSum {
		return nil, nil
	}

	depth := radiiSum - distance

	if depth < 0 {
		depth = 0
	}

	// The centers coincide: the direction is undefined, so a stable
	// canonical one is chosen. It is mirrored when the circles are
	// swapped unless the radii are equal, in which case no direction
	// can be distinguished in the first place.
	if distance <= tolerance {
		normal := Right()

		if one.radius > other.radius {
			normal = Left()
		}

		return &Manifold{
			Point:  one.center,
			Normal: normal,
			Depth:  radiiSum,
		}, nil
	}

	// The distance is known to be positive here, so the magnitude is
	// divided out directly. Vector.Normalize can't be used because it
	// treats vectors shorter than the coarse Epsilon as zero.
	normal := delta.MultiplyByScalar(1.0 / distance)

	// One circle inside the other: the contact point is the center of
	// the contained circle, which lies in both circles. Otherwise the
	// contact point is the middle between the two boundary points
	// facing each other, which also lies in both circles.
	if distance+math.Min(one.radius, other.radius) <=
		math.Max(one.radius, other.radius) {
		point := one.center

		if one.radius > other.radius {
			point = other.center
		}

		return &Manifold{
			Point:  point,
			Normal: normal,
			Depth:  depth,
		}, nil
	}

	oneSurface := one.center.Add(normal.MultiplyByScalar(one.radius))
	otherSurface := other.center.Subtract(normal.MultiplyByScalar(other.radius))
	point := oneSurface.Add(otherSurface).MultiplyByScalar(0.5)

	return &Manifold{
		Point:  point,
		Normal: normal,
		Depth:  depth,
	}, nil
}

// manifoldCircleToRectangle returns the contact manifold of a circle and
// a rectangle. The normal points from the circle to the rectangle.
func manifoldCircleToRectangle(circle *Circle, rect *Rectangle) (*Manifold, error) {
	manifold, err := manifoldRectangleToCircle(rect, circle)

	if err != nil || manifold == nil {
		return manifold, err
	}

	manifold.Normal = manifold.Normal.MultiplyByScalar(-1)

	return manifold, nil
}

// manifoldRectangleToCircle returns the contact manifold of a rectangle
// and a circle. The normal points from the rectangle to the circle.
func manifoldRectangleToCircle(rect *Rectangle, circle *Circle) (*Manifold, error) {
	// Transform the circle center to the rectangle's local space, where
	// the rectangle is axis-aligned.
	localCenter := manifoldWorldToLocalPoint(rect, circle.center)
	extents := rect.extents

	// The point of the rectangle closest to the circle center.
	closest := NewVector(
		manifoldClamp(localCenter.X, -extents.X, extents.X),
		manifoldClamp(localCenter.Y, -extents.Y, extents.Y))
	// The vector from that point to the circle center.
	delta := localCenter.Subtract(closest)
	distance := delta.Magnitude()
	tolerance := manifoldTolerance *
		(1.0 + distance + circle.radius + math.Abs(localCenter.X) +
			math.Abs(localCenter.Y))

	// The circle center is outside the rectangle (or on its boundary).
	if distance > tolerance {
		// The shapes don't overlap. The comparison is exactly the one
		// used by CollisionRectangleToCircle (the closest point must be
		// inside the circle), so touching shapes intersect and the
		// empty manifold agrees with the collision verdict.
		if delta.SquaredMagnitude() > circle.radius*circle.radius {
			return nil, nil
		}

		// The distance is known to be positive here, so the magnitude is
		// divided out directly. Vector.Normalize can't be used because
		// it treats vectors shorter than the coarse Epsilon as zero.
		normal := delta.MultiplyByScalar(1.0 / distance)

		// The closest point of the rectangle lies on its boundary and,
		// since the shapes overlap, inside the circle as well; it is a
		// valid contact point for both.
		return &Manifold{
			Point:  manifoldLocalToWorldPoint(rect, closest),
			Normal: normal.Rotate(rect.angle),
			Depth:  circle.radius - distance,
		}, nil
	}

	// The circle center is inside the rectangle (or exactly on its
	// boundary). The shapes are separated along the normal of the face
	// the center is closest to, so the circle leaves through that face.
	distanceX := extents.X - math.Abs(localCenter.X)
	distanceY := extents.Y - math.Abs(localCenter.Y)
	var normal Vector
	var distanceToFace float64

	if distanceX < distanceY {
		normal = NewVector(manifoldSignNonZero(localCenter.X), 0)
		distanceToFace = distanceX
	} else {
		normal = NewVector(0, manifoldSignNonZero(localCenter.Y))
		distanceToFace = distanceY
	}

	// The circle center lies inside both shapes, so it is used as the
	// contact point; it is independent of the argument order even when
	// the centers coincide.
	return &Manifold{
		Point:  manifoldLocalToWorldPoint(rect, localCenter),
		Normal: normal.Rotate(rect.angle),
		Depth:  distanceToFace + circle.radius,
	}, nil
}

// manifoldRectangleToRectangle returns the contact manifold of two
// rectangles. The normal points from the first rectangle to the second.
func manifoldRectangleToRectangle(one, other *Rectangle) (*Manifold, error) {
	// Work with a canonical rectangle order so the same geometry always
	// produces the same result regardless of the argument order, and so
	// swapping the arguments deterministically negates the normal even
	// when the centers offset is perpendicular to the minimum axis or
	// the centers coincide.
	first, second, swapped := manifoldCanonicalRectanglePair(one, other)
	manifold, err := manifoldRectangles(first, second)

	if err != nil || manifold == nil {
		return manifold, err
	}

	if swapped {
		manifold.Normal = manifold.Normal.MultiplyByScalar(-1)
	}

	return manifold, nil
}

// manifoldRectangles computes the contact manifold of two rectangles in
// the given order with the normal pointing from the first one to the
// second one.
func manifoldRectangles(one, other *Rectangle) (*Manifold, error) {
	t := other.center.Subtract(one.center)

	// The four candidate separating axes: the face normals of both
	// rectangles.
	axes := [4]Vector{one.xAxis, one.yAxis, other.xAxis, other.yAxis}

	// The projection radii of both rectangles onto each axis.
	radiusOne := [4]float64{
		one.extents.X,
		one.extents.Y,
		manifoldProjectedRadius(one, other.xAxis),
		manifoldProjectedRadius(one, other.yAxis),
	}
	radiusOther := [4]float64{
		manifoldProjectedRadius(other, one.xAxis),
		manifoldProjectedRadius(other, one.yAxis),
		other.extents.X,
		other.extents.Y,
	}

	// Floating point rounding can make an exact touch look like a tiny
	// overlap; such penetrations are clamped to zero below. Anything
	// beyond that is a genuine separation.
	scale := 1.0 + t.Magnitude() + one.extents.X + one.extents.Y +
		other.extents.X + other.extents.Y
	roundingSlack := 1e-12 * scale

	minIndex := -1
	minPenetration := math.Inf(1)

	for i := range axes {
		penetration := radiusOne[i] + radiusOther[i] -
			math.Abs(Dot(t, axes[i]))

		// A separating axis exists: no overlap. Like
		// CollisionRectangleToRectangle, an exact touch still
		// intersects; the comparison is relaxed only for rounding.
		if penetration < -roundingSlack {
			return nil, nil
		}

		// Strict comparison keeps the choice deterministic when
		// several axes give the same penetration.
		if penetration < minPenetration {
			minPenetration = penetration
			minIndex = i
		}
	}

	normal := axes[minIndex]

	if Dot(t, normal) < 0 {
		normal = normal.MultiplyByScalar(-1)
	}

	// Choose the reference face on the first rectangle if the axis
	// belongs to it and on the second one otherwise. The reference
	// normal points from the reference rectangle to the incident one.
	var reference, incident *Rectangle
	referenceNormal := normal

	if minIndex < 2 {
		reference, incident = one, other
	} else {
		reference, incident = other, one
		referenceNormal = normal.MultiplyByScalar(-1)
	}

	point := manifoldContactPoint(reference, incident, referenceNormal)
	depth := minPenetration

	if depth < 0 {
		depth = 0
	}

	return &Manifold{
		Point:  point,
		Normal: normal,
		Depth:  depth,
	}, nil
}

// manifoldContactPoint returns a point lying in the overlap of the two
// rectangles: the centroid of their intersection polygon. The centroid
// of a convex polygon lies inside it, so it belongs to both rectangles,
// including the containment case. The fallback, used only when
// numerical degeneration leaves no polygon, is the middle between the
// reference face and the incident face. The normal points from the
// reference rectangle to the incident one.
func manifoldContactPoint(reference, incident *Rectangle, normal Vector) Vector {
	polygon := manifoldClipPolygon(
		manifoldRectanglePolygon(reference),
		manifoldRectanglePolygon(incident))

	if len(polygon) == 0 {
		supportReference, _ := manifoldSupportPoint(
			manifoldVertexList(reference), normal)
		supportIncident, _ := manifoldSupportPoint(
			manifoldVertexList(incident), normal.MultiplyByScalar(-1))

		return supportReference.Add(supportIncident).MultiplyByScalar(0.5)
	}

	centroid := Zero()

	for _, point := range polygon {
		centroid = centroid.Add(point)
	}

	return centroid.MultiplyByScalar(1.0 / float64(len(polygon)))
}

// manifoldRectanglePolygon returns the rectangle vertices as a
// counter-clockwise polygon.
func manifoldRectanglePolygon(rect *Rectangle) []Vector {
	vertices := rect.Vertices()
	polygon := []Vector{vertices[0], vertices[1], vertices[2], vertices[3]}

	if manifoldSignedArea(polygon) < 0 {
		polygon[0], polygon[1], polygon[2], polygon[3] =
			polygon[3], polygon[2], polygon[1], polygon[0]
	}

	return polygon
}

// manifoldSignedArea returns the signed area of the polygon; it is
// positive for a counter-clockwise polygon.
func manifoldSignedArea(polygon []Vector) float64 {
	area := 0.0

	for i := range polygon {
		next := (i + 1) % len(polygon)
		area += polygon[i].X*polygon[next].Y -
			polygon[next].X*polygon[i].Y
	}

	return area / 2.0
}

// manifoldClipPolygon clips the subject convex polygon by the clip
// convex polygon using the Sutherland-Hodgman algorithm. It returns the
// vertices of the intersection polygon; the result is empty if the
// polygons don't overlap.
func manifoldClipPolygon(subject, clip []Vector) []Vector {
	if len(subject) == 0 || len(clip) < 3 {
		return nil
	}

	output := append([]Vector{}, subject...)

	for i := range clip {
		if len(output) == 0 {
			return nil
		}

		edgeStart := clip[i]
		edgeEnd := clip[(i+1)%len(clip)]
		input := output
		output = make([]Vector, 0, len(input)+1)

		// A point is inside for a counter-clockwise clip polygon when it
		// lies to the left of the directed edge (or on it).
		for j := range input {
			current := input[j]
			previous := input[(j+len(input)-1)%len(input)]
			currentInside := Cross(edgeEnd.Subtract(edgeStart),
				current.Subtract(edgeStart)) >= 0
			previousInside := Cross(edgeEnd.Subtract(edgeStart),
				previous.Subtract(edgeStart)) >= 0

			if currentInside {
				if !previousInside {
					output = append(output,
						manifoldSegmentIntersection(previous, current,
							edgeStart, edgeEnd))
				}

				output = append(output, current)
			} else if previousInside {
				output = append(output,
					manifoldSegmentIntersection(previous, current,
						edgeStart, edgeEnd))
			}
		}
	}

	return output
}

// manifoldSegmentIntersection returns the intersection of the segment
// from one to two with the infinite line through lineStart and lineEnd.
func manifoldSegmentIntersection(one, two, lineStart, lineEnd Vector) Vector {
	direction := two.Subtract(one)
	line := lineEnd.Subtract(lineStart)
	denominator := Cross(direction, line)

	if math.Abs(denominator) < manifoldTolerance {
		// The segments are parallel; the point is already on the edge,
		// so either endpoint is acceptable.
		return two
	}

	t := Cross(lineStart.Subtract(one), line) / denominator

	return one.Add(direction.MultiplyByScalar(t))
}

// manifoldCanonicalRectanglePair orders the rectangles by their geometry
// so the same pair is always processed in the same order regardless of
// the order of the arguments. The boolean reports whether the arguments
// were swapped.
func manifoldCanonicalRectanglePair(one, other *Rectangle) (*Rectangle, *Rectangle, bool) {
	if manifoldRectangleLess(other, one) {
		return other, one, true
	}

	return one, other, false
}

// manifoldRectangleLess reports whether the first rectangle precedes
// the second one in the canonical geometric order.
func manifoldRectangleLess(one, other *Rectangle) bool {
	if one.center.X != other.center.X {
		return one.center.X < other.center.X
	}

	if one.center.Y != other.center.Y {
		return one.center.Y < other.center.Y
	}

	if one.angle != other.angle {
		return one.angle < other.angle
	}

	if one.extents.X != other.extents.X {
		return one.extents.X < other.extents.X
	}

	return one.extents.Y < other.extents.Y
}

// manifoldProjectedRadius returns the radius of the projection of the
// rectangle onto the given unit axis.
func manifoldProjectedRadius(rect *Rectangle, axis Vector) float64 {
	return rect.extents.X*math.Abs(Dot(rect.xAxis, axis)) +
		rect.extents.Y*math.Abs(Dot(rect.yAxis, axis))
}

// manifoldVertexList returns the rectangle vertices as a slice.
func manifoldVertexList(rect *Rectangle) []Vector {
	vertices := rect.Vertices()

	return vertices[:]
}

// manifoldSupportPoint returns the point furthest along the given
// direction and its index.
func manifoldSupportPoint(points []Vector, direction Vector) (Vector, int) {
	best := points[0]
	bestIndex := 0
	bestProjection := Dot(best, direction)

	for i, point := range points[1:] {
		projection := Dot(point, direction)

		if projection > bestProjection {
			best = point
			bestIndex = i + 1
			bestProjection = projection
		}
	}

	return best, bestIndex
}

// manifoldWorldToLocalPoint transforms a point from the world space to
// the rectangle's local space.
func manifoldWorldToLocalPoint(rect *Rectangle, point Vector) Vector {
	return point.Subtract(rect.center).Rotate(-rect.angle)
}

// manifoldLocalToWorldPoint transforms a point from the rectangle's
// local space to the world space.
func manifoldLocalToWorldPoint(rect *Rectangle, point Vector) Vector {
	return point.Rotate(rect.angle).Add(rect.center)
}

// manifoldClamp limits the value to the given range.
func manifoldClamp(value, min, max float64) float64 {
	if value < min {
		return min
	}

	if value > max {
		return max
	}

	return value
}

// manifoldSignNonZero returns the sign of the value or 1 if the value
// is zero.
func manifoldSignNonZero(value float64) float64 {
	if value < 0 {
		return -1
	}

	return 1
}
