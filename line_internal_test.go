package cirno

import (
	"testing"

	"github.com/stretchr/testify/assert"
)

func newTestLine(ax, ay, bx, by float64) *Line {
	line, err := NewLine(NewVector(ax, ay), NewVector(bx, by))

	if err != nil {
		panic(err)
	}

	return line
}

func TestSegmentsIntersectionCollinearOverlapEndpoints(t *testing.T) {
	one := newTestLine(0, 0, 3, 0)
	other := newTestLine(1, 0, 4, 0)

	inter := intersectSegments(one, other)
	assert.True(t, inter.intersects)
	assert.True(t, inter.overlap)
	assert.True(t, inter.first.ApproximatelyEqual(NewVector(1, 0)))
	assert.True(t, inter.second.ApproximatelyEqual(NewVector(3, 0)))

	// Swapping the segments and reversing the endpoints doesn't
	// change the geometry.
	for _, pair := range [][2]*Line{
		{other, one},
		{newTestLine(3, 0, 0, 0), other},
		{one, newTestLine(4, 0, 1, 0)},
		{newTestLine(4, 0, 1, 0), newTestLine(3, 0, 0, 0)},
	} {
		swapped := intersectSegments(pair[0], pair[1])
		assert.True(t, swapped.intersects)
		assert.True(t, swapped.overlap)
		assert.True(t, swapped.first.ApproximatelyEqual(inter.first))
		assert.True(t, swapped.second.ApproximatelyEqual(inter.second))
	}
}

func TestSegmentsIntersectionContainment(t *testing.T) {
	big := newTestLine(0, 0, 4, 0)
	small := newTestLine(1, 0, 2, 0)

	inter := intersectSegments(big, small)
	assert.True(t, inter.intersects)
	assert.True(t, inter.overlap)
	assert.True(t, inter.first.ApproximatelyEqual(NewVector(1, 0)))
	assert.True(t, inter.second.ApproximatelyEqual(NewVector(2, 0)))

	swapped := intersectSegments(small, big)
	assert.True(t, swapped.intersects)
	assert.True(t, swapped.overlap)
	assert.True(t, swapped.first.ApproximatelyEqual(inter.first))
	assert.True(t, swapped.second.ApproximatelyEqual(inter.second))

	// The larger segment contains the smaller one completely.
	assert.False(t, intersectSegments(
		newTestLine(0, 0, 4, 0), newTestLine(5, 0, 6, 0)).intersects)
}

func TestSegmentsIntersectionReversedEndpoints(t *testing.T) {
	one := newTestLine(0, 0, 3, 0)
	other := newTestLine(3, 0, 0, 0)

	inter := intersectSegments(one, other)
	assert.True(t, inter.intersects)
	assert.True(t, inter.overlap)
	assert.True(t, inter.first.ApproximatelyEqual(NewVector(0, 0)))
	assert.True(t, inter.second.ApproximatelyEqual(NewVector(3, 0)))
}

func TestSegmentsIntersectionZeroLength(t *testing.T) {
	zeroAtOrigin := &Line{p: NewVector(0, 0), q: NewVector(0, 0)}
	zeroAtOne := &Line{p: NewVector(1, 0), q: NewVector(1, 0)}
	zeroAway := &Line{p: NewVector(5, 5), q: NewVector(5, 5)}
	segment := newTestLine(0, 0, 3, 0)

	// Two coincident zero-length segments touch.
	inter := intersectSegments(zeroAtOrigin, &Line{
		p: NewVector(0, 0), q: NewVector(0, 0),
	})
	assert.True(t, inter.intersects)
	assert.False(t, inter.overlap)
	assert.True(t, inter.first.ApproximatelyEqual(NewVector(0, 0)))

	// A zero-length segment lying on another one touches it.
	inter = intersectSegments(zeroAtOne, segment)
	assert.True(t, inter.intersects)
	assert.False(t, inter.overlap)
	assert.True(t, inter.first.ApproximatelyEqual(NewVector(1, 0)))

	// The same happens when the zero-length segment is the first argument.
	inter = intersectSegments(segment, zeroAtOne)
	assert.True(t, inter.intersects)
	assert.True(t, inter.first.ApproximatelyEqual(NewVector(1, 0)))

	// A zero-length segment beyond the other one doesn't touch it.
	assert.False(t, intersectSegments(zeroAway, segment).intersects)
	assert.False(t, intersectSegments(segment, zeroAway).intersects)

	// A zero-length segment off the supporting line doesn't touch it.
	offLine := &Line{p: NewVector(1, 1), q: NewVector(1, 1)}
	assert.False(t, intersectSegments(offLine, segment).intersects)
}

func TestSegmentsIntersectionAABBSides(t *testing.T) {
	// A line crossing a grid cell exactly through two of its corners
	// must be detected against every side of that cell.
	cell, err := newAABB(NewVector(0, 0), NewVector(10, 10))
	assert.Nil(t, err)

	diagonal := newTestLine(-5, -5, 15, 15)
	hit, err := cell.collidesLine(diagonal)
	assert.Nil(t, err)
	assert.True(t, hit)

	// The other diagonal touches the remaining two corners.
	antiDiagonal := newTestLine(-5, 15, 15, -5)
	hit, err = cell.collidesLine(antiDiagonal)
	assert.Nil(t, err)
	assert.True(t, hit)

	// A line grazing one single corner.
	cornerGrazing := newTestLine(-5, 5, 5, 15)
	hit, err = cell.collidesLine(cornerGrazing)
	assert.Nil(t, err)
	assert.True(t, hit)

	// A line that doesn't overlap the cell.
	miss, err := cell.collidesLine(newTestLine(-5, -5, -1, -1))
	assert.Nil(t, err)
	assert.False(t, miss)
}
