package cirno

import (
	"fmt"
	"math"
	"sort"
)

// Line represents a geometric euclidian line segment
// from p to q.
type Line struct {
	p     Vector
	q     Vector
	angle float64
	tag
	data
	domain
}

// TypeName returns the name of the shape type.
func (l *Line) TypeName() string {
	return "Line"
}

// Center returns the coordinates of the middle point
// between p and q.
func (l *Line) Center() Vector {
	return NewVector((l.q.X+l.p.X)/2.0, (l.q.Y+l.p.Y)/2.0)
}

// Angle returns the rotation angle of the line (un degrees).
func (l *Line) Angle() float64 {
	return l.angle
}

// AngleRadians returns the rotation angle of the line (un radians).
func (l *Line) AngleRadians() float64 {
	return l.angle * DegToRad
}

// P returns the starting point of the line.
func (l *Line) P() Vector {
	return l.p
}

// Q returns the ending point of the line.
func (l *Line) Q() Vector {
	return l.q
}

// Move moves the line in the specified direction
// and returns its new position.
func (l *Line) Move(direction Vector) Vector {
	l.q = l.q.Add(direction)
	l.p = l.p.Add(direction)

	return l.Center()
}

// SetPosition sets the position of the line
// to the given coordinates.
func (l *Line) SetPosition(pos Vector) Vector {
	direction := pos.Subtract(l.Center())

	return l.Move(direction)
}

// SetAngle sets the rotation angle of the line
// to the specified value (in degrees).
func (l *Line) SetAngle(angle float64) float64 {
	return l.Rotate(angle - l.angle)
}

// SetAngleRadians sets the rotation angle of the line
// to the specified value (in radians).
func (l *Line) SetAngleRadians(angle float64) float64 {
	return l.RotateRadians(angle - l.angle)
}

// Rotate rotates the line at the
// specified angle (in degrees).
//
// Returns the rotation angle of
// the line (in degrees).
func (l *Line) Rotate(angle float64) float64 {
	center := l.Center()
	pv := l.p.Subtract(center)
	qv := l.q.Subtract(center)

	pv = pv.Rotate(angle)
	qv = qv.Rotate(angle)

	l.p = center.Add(pv)
	l.q = center.Add(qv)

	l.angle += angle
	l.angle = AdjustAngle(l.angle)

	return l.angle
}

// RotateRadians rotates the line at the
// specified angle (in radians).
//
// Returns the rotation angle of
// the line (in radians).
func (l *Line) RotateRadians(angle float64) float64 {
	return l.Rotate(angle*RadToDeg) * DegToRad
}

// RotateAround rotates the line around the base point.
func (l *Line) RotateAround(angle float64, base Vector) Vector {
	center := l.Center()
	cp := l.p.Subtract(center)
	cq := l.q.Subtract(center)

	center = center.RotateAround(angle, base)
	l.p = center.Add(cp)
	l.q = center.Add(cq)

	return center
}

// RotateAroundRadians rotates the line around the base point at the
// angle in radians.
func (l *Line) RotateAroundRadians(angle float64, base Vector) Vector {
	center := l.Center()
	cp := l.p.Subtract(center)
	cq := l.q.Subtract(center)

	center = center.RotateAroundRadians(angle, base)
	l.p = center.Add(cp)
	l.q = center.Add(cq)

	return center
}

// Length returns the length of the line.
func (l *Line) Length() float64 {
	return l.q.Subtract(l.p).Magnitude()
}

// SquaredLength returns the length of the line
// in the power of 2.
func (l *Line) SquaredLength() float64 {
	return l.q.Subtract(l.p).SquaredMagnitude()
}

// ContainsPoint detects if the point lies on the line.
//
// The check is tolerant: a point whose distance to the
// segment doesn't exceed Epsilon is considered to lie on it.
func (l *Line) ContainsPoint(point Vector) bool {
	pq := l.q.Subtract(l.p)
	pp := point.Subtract(l.p)

	// A zero-length segment is just a point.
	if pq.Magnitude() < Epsilon {
		return point.ApproximatelyEqual(l.p)
	}

	// The perpendicular distance from the point to the
	// infinite line the segment lies on.
	distance := math.Abs(Cross(pq, pp)) / pq.Magnitude()

	if distance > Epsilon {
		return false
	}

	// The parameter of the point's projection onto the segment.
	// The tolerance is expressed in units of length and converted
	// to the parameter of the segment's direction.
	t := Dot(pp, pq) / Dot(pq, pq)
	tTolerance := Epsilon / pq.Magnitude()

	return t >= -tTolerance && t <= 1.0+tTolerance
}

// Orientation returns 0 if the point is collinear to the line,
// 1 if orientation is clockwise,
// -1 if orientation is counter-clockwise.
//
// Values within Epsilon of zero are treated as collinear.
func (l *Line) Orientation(point Vector) int {
	val := (l.q.Y-l.p.Y)*(point.X-l.q.X) -
		(l.q.X-l.p.X)*(point.Y-l.q.Y)

	if math.Abs(val) < Epsilon {
		return 0
	}

	if val > 0 {
		return 1
	}

	return -1
}

// GetBoundingBox returns the bounding box for the line.
func (l *Line) GetBoundingBox() (Vector, Vector) {
	min := NewVector(math.Min(l.p.X, l.q.X), math.Min(l.p.Y, l.q.Y))
	max := NewVector(math.Max(l.p.X, l.q.X), math.Max(l.p.Y, l.q.Y))

	return min, max
}

// CollinearTo returns true if the lines are collinear,
// and false otherwise.
func (l *Line) CollinearTo(other *Line) (bool, error) {
	if other == nil {
		return false, fmt.Errorf("the line is nil")
	}

	lVec := l.q.Subtract(l.p)
	otherVec := other.q.Subtract(other.p)

	return lVec.CollinearTo(otherVec)
}

// SameLineWith returns true if two line segments
// lie on the same line.
func (l *Line) SameLineWith(other *Line) (bool, error) {
	if other == nil {
		return false, fmt.Errorf("the line is nil")
	}

	projP := l.ProjectPoint(other.p)
	projQ := l.ProjectPoint(other.q)

	return projP.ApproximatelyEqual(other.p) &&
		projQ.ApproximatelyEqual(other.q), nil
}

// ParallelTo checks if two line segments are collinear but
// don't lie on the same line.
func (l *Line) ParallelTo(other *Line) (bool, error) {
	if other == nil {
		return false, fmt.Errorf("the line is nil")
	}

	collinear, err := l.CollinearTo(other)

	if err != nil {
		return false, err
	}

	sameLine, err := l.SameLineWith(other)

	if err != nil {
		return false, err
	}

	return collinear && !sameLine, nil
}

// ProjectPoint returns the projection of the point
// onto the line.
func (l *Line) ProjectPoint(point Vector) Vector {
	t := ((point.X-l.p.X)*(l.q.X-l.p.X) + (point.Y-l.p.Y)*(l.q.Y-l.p.Y)) /
		((l.q.X-l.p.X)*(l.q.X-l.p.X) + (l.q.Y-l.p.Y)*(l.q.Y-l.p.Y))

	return NewVector(l.p.X+t*(l.q.X-l.p.X), l.p.Y+t*(l.q.Y-l.p.Y))
}

// isPointRightOfLine returns true if the given point
// is located to the right of the line, and false otherwise.
func (l *Line) isPointRightOfLine(p Vector) (bool, error) {
	lTmp, err := NewLine(Zero(), l.q.Subtract(l.p))

	if err != nil {
		return false, err
	}

	pTmp := p.Subtract(l.p)

	return Cross(lTmp.q, pTmp) < 0, nil
}

// segmentSide returns the signed distance from the point to the
// supporting line of the segment directed from a to b.
//
// Points to the left of the direction have a positive distance.
func segmentSide(a, b, point Vector) float64 {
	ab := b.Subtract(a)
	length := ab.Magnitude()

	if length < Epsilon {
		return Distance(a, point)
	}

	return Cross(ab, point.Subtract(a)) / length
}

// segmentParameter returns the parameter of the projection of the point
// onto the segment directed from a to b: 0.0 corresponds to a and
// 1.0 corresponds to b.
func segmentParameter(a, b, point Vector) float64 {
	ab := b.Subtract(a)
	lengthSquared := Dot(ab, ab)

	if lengthSquared < Epsilon*Epsilon {
		return 0.0
	}

	return Dot(point.Subtract(a), ab) / lengthSquared
}

// sideSign reduces the signed distance to the supporting line
// of a segment to -1, 0 or 1 according to Epsilon.
func sideSign(side float64) int {
	if side > Epsilon {
		return 1
	}

	if side < -Epsilon {
		return -1
	}

	return 0
}

// comparePoints orders two points lexicographically.
func comparePoints(a, b Vector) int {
	if a.X < b.X {
		return -1
	}

	if a.X > b.X {
		return 1
	}

	if a.Y < b.Y {
		return -1
	}

	if a.Y > b.Y {
		return 1
	}

	return 0
}

// pointOnSegment returns true if the point lies on the segment
// directed from a to b within the tolerance Epsilon.
func pointOnSegment(a, b, point Vector) bool {
	length := Distance(a, b)

	if length < Epsilon {
		return point.ApproximatelyEqual(a)
	}

	param := segmentParameter(a, b, point)
	paramTolerance := Epsilon / length

	return math.Abs(segmentSide(a, b, point)) <= Epsilon &&
		param >= -paramTolerance &&
		param <= 1.0+paramTolerance
}

// segmentsIntersection describes the intersection of two line segments.
type segmentsIntersection struct {
	// intersects is true if the segments share at least one point.
	intersects bool
	// overlap is true if the segments overlap along a direction,
	// i.e. their intersection is a segment rather than a single point.
	overlap bool
	// first is the only contact point if overlap is false and
	// one of the overlap endpoints otherwise.
	first Vector
	// second is the other overlap endpoint. It's only meaningful
	// if overlap is true.
	second Vector
}

// finiteVector returns true if all the coordinates of the vector
// are finite numbers.
func finiteVector(v Vector) bool {
	return !math.IsNaN(v.X) && !math.IsInf(v.X, 0) &&
		!math.IsNaN(v.Y) && !math.IsInf(v.Y, 0)
}

// intersectSegments computes the intersection of two line segments.
//
// The result doesn't depend on the order of the arguments or on the
// order of the endpoints inside each segment: the endpoints are
// canonicalised before the computation.
func intersectSegments(one, other *Line) segmentsIntersection {
	if !finiteVector(one.p) || !finiteVector(one.q) ||
		!finiteVector(other.p) || !finiteVector(other.q) {
		return segmentsIntersection{}
	}

	a1, a2 := canonicalEndpoints(one.p, one.q)
	b1, b2 := canonicalEndpoints(other.p, other.q)

	// Order the segments themselves so swapping the arguments
	// doesn't change the computation.
	if comparePoints(b1, a1) < 0 ||
		(comparePoints(b1, a1) == 0 && comparePoints(b2, a2) < 0) {
		a1, a2, b1, b2 = b1, b2, a1, a2
	}

	aLength := Distance(a1, a2)
	bLength := Distance(b1, b2)

	// Zero-length segments are points.
	if aLength < Epsilon && bLength < Epsilon {
		if !a1.ApproximatelyEqual(b1) {
			return segmentsIntersection{}
		}

		return segmentsIntersection{
			intersects: true,
			first:      a1.Add(b1).MultiplyByScalar(0.5),
		}
	}

	if aLength < Epsilon {
		if !pointOnSegment(b1, b2, a1) {
			return segmentsIntersection{}
		}

		return segmentsIntersection{intersects: true, first: a1}
	}

	if bLength < Epsilon {
		if !pointOnSegment(a1, a2, b1) {
			return segmentsIntersection{}
		}

		return segmentsIntersection{intersects: true, first: b1}
	}

	aToB1Side := segmentSide(a1, a2, b1)
	aToB2Side := segmentSide(a1, a2, b2)
	bToA1Side := segmentSide(b1, b2, a1)
	bToA2Side := segmentSide(b1, b2, a2)

	// If both endpoints of one segment are on the same side of
	// the other segment's supporting line, there is no intersection.
	// Zero distances are skipped because a collinear endpoint
	// still touches the other segment.
	b1SideSign := sideSign(aToB1Side)
	b2SideSign := sideSign(aToB2Side)

	if b1SideSign != 0 && b1SideSign == b2SideSign {
		return segmentsIntersection{}
	}

	a1SideSign := sideSign(bToA1Side)
	a2SideSign := sideSign(bToA2Side)

	if a1SideSign != 0 && a1SideSign == a2SideSign {
		return segmentsIntersection{}
	}

	// The segments are collinear when all the endpoint distances to
	// the other segment's supporting line vanish.
	if math.Abs(aToB1Side) <= Epsilon &&
		math.Abs(aToB2Side) <= Epsilon &&
		math.Abs(bToA1Side) <= Epsilon &&
		math.Abs(bToA2Side) <= Epsilon {
		return intersectCollinearSegments(a1, a2, b1, b2, aLength)
	}

	r := a2.Subtract(a1)
	s := b2.Subtract(b1)
	rxs := Cross(r, s)

	// Parallel but not collinear segments don't intersect.
	if rxs == 0.0 {
		return segmentsIntersection{}
	}

	paramTolerance := Epsilon / aLength
	otherParamTolerance := Epsilon / bLength
	t := Cross(b1.Subtract(a1), s) / rxs
	u := Cross(b1.Subtract(a1), r) / rxs

	if t < -paramTolerance || t > 1.0+paramTolerance ||
		u < -otherParamTolerance || u > 1.0+otherParamTolerance {
		return segmentsIntersection{}
	}

	// Clamp the parameters in case the intersection was found
	// slightly outside the segments because of rounding.
	t = math.Max(0.0, math.Min(1.0, t))
	u = math.Max(0.0, math.Min(1.0, u))

	// Snapping the points to the endpoints avoids the accumulation
	// of rounding errors when the intersection is an endpoint.
	pointOnA := segmentPoint(a1, a2, t, paramTolerance)
	pointOnB := segmentPoint(b1, b2, u, otherParamTolerance)
	contact := pointOnA.Add(pointOnB).MultiplyByScalar(0.5)

	return segmentsIntersection{intersects: true, first: contact}
}

// intersectCollinearSegments computes the intersection of two collinear
// segments. The segments must already be canonicalised.
func intersectCollinearSegments(a1, a2, b1, b2 Vector, aLength float64) segmentsIntersection {
	b1Param := segmentParameter(a1, a2, b1)
	b2Param := segmentParameter(a1, a2, b2)
	paramTolerance := Epsilon / aLength

	low := math.Min(b1Param, b2Param)
	high := math.Max(b1Param, b2Param)

	// The projections of the segments onto the same line don't overlap.
	if low > 1.0+paramTolerance || high < -paramTolerance {
		return segmentsIntersection{}
	}

	low = math.Max(0.0, low)
	high = math.Min(1.0, high)

	// The projections touch at a single point.
	if high-low <= paramTolerance {
		param := (low + high) / 2.0

		return segmentsIntersection{
			intersects: true,
			first:      segmentPoint(a1, a2, param, paramTolerance),
		}
	}

	return segmentsIntersection{
		intersects: true,
		overlap:    true,
		first:      segmentPoint(a1, a2, low, paramTolerance),
		second:     segmentPoint(a1, a2, high, paramTolerance),
	}
}

// segmentPoint returns the point of the segment directed from a to b
// at the given parameter. Parameters close to the segment ends are
// snapped to the actual endpoints.
func segmentPoint(a, b Vector, param, paramTolerance float64) Vector {
	if param <= paramTolerance {
		return a
	}

	if param >= 1.0-paramTolerance {
		return b
	}

	return a.Add(b.Subtract(a).MultiplyByScalar(param))
}

// canonicalEndpoints returns the endpoints of a segment in a
// deterministic lexicographic order.
func canonicalEndpoints(a, b Vector) (Vector, Vector) {
	if comparePoints(b, a) < 0 {
		return b, a
	}

	return a, b
}

// touchesOrCrosses returns true if the line touches
// or crosses the otehr line, and false otherwise.
func (l *Line) touchesOrCrosses(other *Line) (bool, error) {
	if other == nil {
		return false, fmt.Errorf("the line is nil")
	}

	return intersectSegments(l, other).intersects, nil
}

// LinesDistance returns the shortest distance
// between two lines.
func LinesDistance(a, b *Line) (float64, error) {
	if a == nil {
		return math.NaN(),
			fmt.Errorf("the first line is nil")
	}

	if b == nil {
		return math.NaN(),
			fmt.Errorf("the second line is nil")
	}

	apProj := b.ProjectPoint(a.p)
	aqProj := b.ProjectPoint(a.q)
	bpProj := a.ProjectPoint(b.p)
	bqProj := a.ProjectPoint(b.q)
	distances := make([]float64, 0)

	if !b.ContainsPoint(apProj) {
		distances = append(distances,
			math.Min(Distance(a.p, b.p), Distance(a.p, b.q)))
	}

	if !b.ContainsPoint(aqProj) {
		distances = append(distances,
			math.Min(Distance(a.q, b.p), Distance(a.q, b.q)))
	}

	if !a.ContainsPoint(bpProj) {
		distances = append(distances,
			math.Min(Distance(b.p, a.p), Distance(b.p, a.q)))
	}

	if !a.ContainsPoint(bqProj) {
		distances = append(distances,
			math.Min(Distance(b.q, a.p), Distance(b.q, a.q)))
	}

	sort.Slice(distances, func(i, j int) bool {
		return distances[i] < distances[j]
	})

	return distances[0], nil
}

// NewLine returns a new line segment with the given parameters.
//
// The line's endpoints must not coincide: a zero-length segment
// cannot be constructed. Such a segment has no direction and cannot
// be distinguished from a point, so the intersection routines only
// encounter them when the line is built internally.
func NewLine(p Vector, q Vector) (*Line, error) {
	if Distance(p, q) < Epsilon {
		return nil, fmt.Errorf(
			"the length of the line must be positive")
	}

	line := &Line{
		p: p,
		q: q,
	}

	pq := line.q.Subtract(line.p)
	angle, err := Angle(pq, Right())

	if err != nil {
		return nil, err
	}

	if angle < 0 {
		line.angle = 360 + angle
	} else {
		line.angle = angle
	}

	line.treeNodes = []*quadTreeNode{}

	return line, nil
}
