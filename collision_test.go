package cirno_test

import (
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/zergon321/cirno"
)

func TestRectanglesCollision(t *testing.T) {
	r1, err := cirno.NewRectangle(cirno.NewVector(2, 2), 2, 2, 0)
	assert.Nil(t, err)
	r2, err := cirno.NewRectangle(cirno.NewVector(6, 3), 4, 4, 0)
	assert.Nil(t, err)
	r3, err := cirno.NewRectangle(cirno.NewVector(3, 2), 2, 2, 0)
	assert.Nil(t, err)
	r4, err := cirno.NewRectangle(cirno.NewVector(3, 6), 4, 4, 0)
	assert.Nil(t, err)
	r5, err := cirno.NewRectangle(cirno.NewVector(3, 2), 2, 2, 45)
	assert.Nil(t, err)
	r6, err := cirno.NewRectangle(cirno.NewVector(3, 6), 4, 4, 0)
	assert.Nil(t, err)
	r7, err := cirno.NewRectangle(cirno.NewVector(5, 3), 2, 2, 0)
	assert.Nil(t, err)
	r8, err := cirno.NewRectangle(cirno.NewVector(4, 4), 6, 6, 0)
	assert.Nil(t, err)
	r9, err := cirno.NewRectangle(cirno.NewVector(5, 3), 2, 2, 0)
	assert.Nil(t, err)
	r10, err := cirno.NewRectangle(cirno.NewVector(3, 3), 4, 4, 0)
	assert.Nil(t, err)
	r11, err := cirno.NewRectangle(cirno.NewVector(4, 2), 2, 2, 0)
	assert.Nil(t, err)
	r12, err := cirno.NewRectangle(cirno.NewVector(3, 5), 4, 2, 85)
	assert.Nil(t, err)

	result0, err := cirno.CollisionRectangleToRectangle(r1, r2)
	assert.Nil(t, err)
	result1, err := cirno.CollisionRectangleToRectangle(r3, r4)
	assert.Nil(t, err)
	result2, err := cirno.CollisionRectangleToRectangle(r5, r6)
	assert.Nil(t, err)
	result3, err := cirno.CollisionRectangleToRectangle(r7, r8)
	assert.Nil(t, err)
	result4, err := cirno.CollisionRectangleToRectangle(r9, r10)
	assert.Nil(t, err)
	result5, err := cirno.CollisionRectangleToRectangle(r11, r12)
	assert.Nil(t, err)

	assert.False(t, result0)
	assert.False(t, result1)
	assert.False(t, result2)
	assert.True(t, result3)
	assert.True(t, result4)
	assert.True(t, result5)
}

func TestRectangleToCircleCollision(t *testing.T) {
	r1, err := cirno.NewRectangle(cirno.NewVector(3, 2), 4, 2, 45)
	assert.Nil(t, err)
	c1, err := cirno.NewCircle(cirno.NewVector(6, 5), 1.0)
	assert.Nil(t, err)
	r2, err := cirno.NewRectangle(cirno.NewVector(3, 2), 4, 2, 85)
	assert.Nil(t, err)
	c2, err := cirno.NewCircle(cirno.NewVector(3, 4.5), 1.0)
	assert.Nil(t, err)
	r3, err := cirno.NewRectangle(cirno.NewVector(3, 2), 4, 2, 85)
	assert.Nil(t, err)
	c3, err := cirno.NewCircle(cirno.NewVector(3, 2), 0.5)
	assert.Nil(t, err)
	r4, err := cirno.NewRectangle(cirno.NewVector(3, 2), 4, 2, 85)
	assert.Nil(t, err)
	c4, err := cirno.NewCircle(cirno.NewVector(3, 2), 3)
	assert.Nil(t, err)

	res0, err := cirno.CollisionRectangleToCircle(r1, c1)
	assert.Nil(t, err)
	res1, err := cirno.CollisionRectangleToCircle(r2, c2)
	assert.Nil(t, err)
	res2, err := cirno.CollisionRectangleToCircle(r3, c3)
	assert.Nil(t, err)
	res3, err := cirno.CollisionRectangleToCircle(r4, c4)
	assert.Nil(t, err)

	assert.False(t, res0)
	assert.True(t, res1)
	assert.True(t, res2)
	assert.True(t, res3)
}

func TestLinesIntersection(t *testing.T) {
	l1, err := cirno.NewLine(cirno.NewVector(1, 2), cirno.NewVector(5, 5))
	assert.Nil(t, err)
	l2, err := cirno.NewLine(cirno.NewVector(4, 3), cirno.NewVector(6, 1))
	assert.Nil(t, err)
	l3, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(4, 4))
	assert.Nil(t, err)
	l4, err := cirno.NewLine(cirno.NewVector(2, 3), cirno.NewVector(4, 1))
	assert.Nil(t, err)
	l5, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(3, 3))
	assert.Nil(t, err)
	l6, err := cirno.NewLine(cirno.NewVector(4, 4), cirno.NewVector(6, 6))
	assert.Nil(t, err)
	l7, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(3, 3))
	assert.Nil(t, err)
	l8, err := cirno.NewLine(cirno.NewVector(2, 2), cirno.NewVector(4, 4))
	assert.Nil(t, err)
	l9, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(4, 4))
	assert.Nil(t, err)
	l10, err := cirno.NewLine(cirno.NewVector(2, 2), cirno.NewVector(3, 3))
	assert.Nil(t, err)
	l11, err := cirno.NewLine(cirno.NewVector(5, 1), cirno.NewVector(5, 4))
	assert.Nil(t, err)
	l12, err := cirno.NewLine(cirno.NewVector(5, 2), cirno.NewVector(5, 3))
	assert.Nil(t, err)
	l13, err := cirno.NewLine(cirno.NewVector(5, 4), cirno.NewVector(8, 8))
	assert.Nil(t, err)
	l14, err := cirno.NewLine(cirno.NewVector(2, 5), cirno.NewVector(7, 1))
	assert.Nil(t, err)
	l15, err := cirno.NewLine(cirno.NewVector(3, 3), cirno.NewVector(4, 3))
	assert.Nil(t, err)
	l16, err := cirno.NewLine(cirno.NewVector(3, 4), cirno.NewVector(4, 4))
	assert.Nil(t, err)
	l17, err := cirno.NewLine(cirno.NewVector(3, 3), cirno.NewVector(4, 4))
	assert.Nil(t, err)

	res0, err := cirno.IntersectionLineToLine(l1, l2)
	assert.Nil(t, err)
	res1, err := cirno.IntersectionLineToLine(l3, l4)
	assert.Nil(t, err)
	res2, err := cirno.IntersectionLineToLine(l5, l6)
	assert.Nil(t, err)
	res3, err := cirno.IntersectionLineToLine(l9, l10)
	assert.Nil(t, err)
	res4, err := cirno.IntersectionLineToLine(l7, l8)
	assert.Nil(t, err)
	res5, err := cirno.IntersectionLineToLine(l11, l12)
	assert.Nil(t, err)
	res6, err := cirno.IntersectionLineToLine(l13, l14)
	assert.Nil(t, err)
	res7, err := cirno.IntersectionLineToLine(l3, l15)
	assert.Nil(t, err)
	res8, err := cirno.IntersectionLineToLine(l3, l16)
	assert.Nil(t, err)
	res9, err := cirno.IntersectionLineToLine(l3, l3)
	assert.Nil(t, err)
	res10, err := cirno.IntersectionLineToLine(l5, l17)
	assert.Nil(t, err)

	assert.False(t, res0)
	assert.True(t, res1)
	assert.False(t, res2)
	assert.True(t, res3)
	assert.True(t, res4)
	assert.True(t, res5)
	assert.False(t, res6)
	assert.True(t, res7)
	assert.True(t, res8)
	assert.True(t, res9)
	assert.True(t, res10)
}

func TestLineCircleIntersection(t *testing.T) {
	l1, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(5, 6))
	assert.Nil(t, err)
	c1, err := cirno.NewCircle(cirno.NewVector(3, 4), 2)
	assert.Nil(t, err)
	l2, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(5, 2))
	assert.Nil(t, err)
	c2, err := cirno.NewCircle(cirno.NewVector(3, 4), 2)
	assert.Nil(t, err)
	l3, err := cirno.NewLine(cirno.NewVector(1, 1), cirno.NewVector(1, 6))
	assert.Nil(t, err)
	c3, err := cirno.NewCircle(cirno.NewVector(3, 4), 2)
	assert.Nil(t, err)
	l4, err := cirno.NewLine(cirno.NewVector(1, 4), cirno.NewVector(5, 4))
	assert.Nil(t, err)
	c4, err := cirno.NewCircle(cirno.NewVector(6, 4), 3)
	assert.Nil(t, err)

	res0, err := cirno.IntersectionLineToCircle(l1, c1)
	assert.Nil(t, err)
	res1, err := cirno.IntersectionLineToCircle(l2, c2)
	assert.Nil(t, err)
	res2, err := cirno.IntersectionLineToCircle(l3, c3)
	assert.Nil(t, err)
	res3, err := cirno.IntersectionLineToCircle(l4, c4)
	assert.Nil(t, err)

	assert.True(t, res0)
	assert.False(t, res1)
	assert.True(t, res2)
	assert.True(t, res3)
}

func TestLineRectangleIntersection(t *testing.T) {
	l1, err := cirno.NewLine(cirno.NewVector(4, 1), cirno.NewVector(7, 4))
	assert.Nil(t, err)
	r1, err := cirno.NewRectangle(cirno.NewVector(3, 4), 4, 2, 0.0)
	assert.Nil(t, err)
	l2, err := cirno.NewLine(cirno.NewVector(4, 1), cirno.NewVector(7, 4))
	assert.Nil(t, err)
	r2, err := cirno.NewRectangle(cirno.NewVector(6, 2), 2, 2, 0.0)
	assert.Nil(t, err)
	l3, err := cirno.NewLine(cirno.NewVector(4, 1), cirno.NewVector(7, 4))
	assert.Nil(t, err)
	r3, err := cirno.NewRectangle(cirno.NewVector(9, 4), 6, 2, 30.0)
	assert.Nil(t, err)
	l4, err := cirno.NewLine(cirno.NewVector(2, 2), cirno.NewVector(4, 6))
	assert.Nil(t, err)
	r4, err := cirno.NewRectangle(cirno.NewVector(4, 4), 6, 6, 0.0)
	assert.Nil(t, err)
	l5, err := cirno.NewLine(cirno.NewVector(480, 240), cirno.NewVector(720, 240))
	assert.Nil(t, err)
	r5, err := cirno.NewRectangle(cirno.NewVector(600, 228.2171355), 150, 50, 0.0)
	assert.Nil(t, err)

	res0, err := cirno.IntersectionLineToRectangle(l1, r1)
	assert.Nil(t, err)
	res1, err := cirno.IntersectionLineToRectangle(l2, r2)
	assert.Nil(t, err)
	res2, err := cirno.IntersectionLineToRectangle(l3, r3)
	assert.Nil(t, err)
	res3, err := cirno.IntersectionLineToRectangle(l4, r4)
	assert.Nil(t, err)
	res4, err := cirno.IntersectionLineToRectangle(l5, r5)
	assert.Nil(t, err)

	assert.False(t, res0)
	assert.True(t, res1)
	assert.True(t, res2)
	assert.True(t, res3)
	assert.True(t, res4)
}

func TestCirclesCollision(t *testing.T) {
	c1, err := cirno.NewCircle(cirno.NewVector(6, 3), 1)
	assert.Nil(t, err)
	c2, err := cirno.NewCircle(cirno.NewVector(3, 4), 2)
	assert.Nil(t, err)
	c3, err := cirno.NewCircle(cirno.NewVector(6, 3), 2)
	assert.Nil(t, err)
	c4, err := cirno.NewCircle(cirno.NewVector(3, 4), 2)
	assert.Nil(t, err)

	res0, err := cirno.CollisionCircleToCircle(c1, c2)
	assert.Nil(t, err)
	res1, err := cirno.CollisionCircleToCircle(c3, c4)
	assert.Nil(t, err)

	assert.False(t, res0)
	assert.True(t, res1)
}

func TestLineToLineCollisionCases(t *testing.T) {
	newLine := func(ax, ay, bx, by float64) *cirno.Line {
		line, err := cirno.NewLine(cirno.NewVector(ax, ay),
			cirno.NewVector(bx, by))
		assert.Nil(t, err)

		return line
	}

	cases := []struct {
		name     string
		one      *cirno.Line
		other    *cirno.Line
		expected bool
	}{
		{"plain crossing", newLine(0, 0, 4, 4), newLine(0, 4, 4, 0), true},
		{"perpendicular crossing", newLine(0, 0, 3, 0), newLine(1, -1, 1, 1), true},
		{"endpoint touch", newLine(0, 0, 3, 0), newLine(3, 0, 3, 3), true},
		{
			"collinear partial overlap",
			newLine(0, 0, 3, 0), newLine(1, 0, 4, 0), true,
		},
		{"containment", newLine(0, 0, 4, 0), newLine(1, 0, 2, 0), true},
		{"reversed endpoints", newLine(0, 0, 3, 0), newLine(3, 0, 0, 0), true},
		{
			"collinear endpoint touch",
			newLine(0, 0, 2, 0), newLine(2, 0, 5, 0), true,
		},
		{"collinear disjoint", newLine(0, 0, 2, 0), newLine(3, 0, 5, 0), false},
		{"parallel disjoint", newLine(0, 0, 3, 0), newLine(0, 1, 3, 1), false},
		{"separated", newLine(0, 0, 2, 0), newLine(3, 0, 5, 0), false},
	}

	for _, c := range cases {
		res, err := cirno.IntersectionLineToLine(c.one, c.other)
		assert.Nil(t, err)
		assert.Equal(t, c.expected, res, c.name)

		swapped, err := cirno.IntersectionLineToLine(c.other, c.one)
		assert.Nil(t, err)
		assert.Equal(t, c.expected, swapped, c.name+" swapped")

		reversed, err := cirno.NewLine(c.one.Q(), c.one.P())
		assert.Nil(t, err)
		reversedRes, err := cirno.IntersectionLineToLine(reversed, c.other)
		assert.Nil(t, err)
		assert.Equal(t, c.expected, reversedRes, c.name+" reversed")

		resolved, err := cirno.ResolveCollision(c.one, c.other, false)
		assert.Nil(t, err)
		assert.Equal(t, c.expected, resolved, c.name+" ResolveCollision")
	}
}
