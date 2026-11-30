package cirno_test

import (
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/zergon321/cirno"
)

func TestContactLineToCircle(t *testing.T) {
	circle, err := cirno.NewCircle(cirno.NewVector(4, 6), 2)
	assert.Nil(t, err)
	line, err := cirno.NewLine(cirno.NewVector(2, 2), cirno.NewVector(2, 10))
	assert.Nil(t, err)
	contacts, err := cirno.Contact(circle, line)
	assert.Nil(t, err)

	assert.Equal(t, len(contacts), 1)
}

func TestContactCircleToCircle(t *testing.T) {
	circle1, err := cirno.NewCircle(cirno.NewVector(4, 6), 2)
	assert.Nil(t, err)
	circle2, err := cirno.NewCircle(cirno.NewVector(9, 6), 3)
	assert.Nil(t, err)
	contacts, err := cirno.Contact(circle1, circle2)
	assert.Nil(t, err)

	assert.Equal(t, len(contacts), 1)
}

func TestContactLineToLineCases(t *testing.T) {
	newLine := func(ax, ay, bx, by float64) *cirno.Line {
		line, err := cirno.NewLine(cirno.NewVector(ax, ay),
			cirno.NewVector(bx, by))
		assert.Nil(t, err)

		return line
	}

	// Plain crossing.
	one := newLine(0, 0, 4, 4)
	other := newLine(0, 4, 4, 0)
	contacts, err := cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 1)
	assert.True(t, contacts[0].ApproximatelyEqual(cirno.NewVector(2, 2)))

	// Endpoint touch.
	one = newLine(0, 0, 3, 0)
	other = newLine(3, 0, 3, 3)
	contacts, err = cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 1)
	assert.True(t, contacts[0].ApproximatelyEqual(cirno.NewVector(3, 0)))

	// Collinear partial overlap: only the two shared interval
	// endpoints are reported, each exactly once.
	one = newLine(0, 0, 3, 0)
	other = newLine(1, 0, 4, 0)
	contacts, err = cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 2)
	assert.True(t, contacts[0].ApproximatelyEqual(cirno.NewVector(1, 0)))
	assert.True(t, contacts[1].ApproximatelyEqual(cirno.NewVector(3, 0)))

	// Full containment.
	one = newLine(0, 0, 4, 0)
	other = newLine(1, 0, 2, 0)
	contacts, err = cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 2)
	assert.True(t, contacts[0].ApproximatelyEqual(cirno.NewVector(1, 0)))
	assert.True(t, contacts[1].ApproximatelyEqual(cirno.NewVector(2, 0)))

	// Reversed endpoints still describe the same collinear interval.
	one = newLine(0, 0, 3, 0)
	other = newLine(3, 0, 0, 0)
	contacts, err = cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 2)
	assert.True(t, contacts[0].ApproximatelyEqual(cirno.NewVector(0, 0)))
	assert.True(t, contacts[1].ApproximatelyEqual(cirno.NewVector(3, 0)))

	// Collinear touch at a single endpoint.
	one = newLine(0, 0, 2, 0)
	other = newLine(2, 0, 5, 0)
	contacts, err = cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 1)
	assert.True(t, contacts[0].ApproximatelyEqual(cirno.NewVector(2, 0)))

	// Collinear but disjoint.
	one = newLine(0, 0, 2, 0)
	other = newLine(3, 0, 5, 0)
	contacts, err = cirno.ContactLineToLine(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 0)
}

func TestContactLineToLineSymmetry(t *testing.T) {
	newLine := func(ax, ay, bx, by float64) *cirno.Line {
		line, err := cirno.NewLine(cirno.NewVector(ax, ay),
			cirno.NewVector(bx, by))
		assert.Nil(t, err)

		return line
	}

	// A grid of segments covering crossings, touches, collinear
	// overlaps, containment and separation.
	segments := []*cirno.Line{
		newLine(0, 0, 3, 0),
		newLine(1, 0, 4, 0),
		newLine(0, 3, 3, 0),
		newLine(1, 1, 3, 3),
		newLine(3, 0, 1, 0.5),
		newLine(4, 0, 4, 4),
		newLine(-1, 2, 5, -1),
	}

	sameContact := func(a, b []cirno.Vector) bool {
		if len(a) != len(b) {
			return false
		}

		// The order of two overlap endpoints is canonical, but compare
		// every pair anyway so the test is about geometry, not ordering.
		for _, pa := range a {
			found := false

			for _, pb := range b {
				if pa.ApproximatelyEqual(pb) {
					found = true

					break
				}
			}

			if !found {
				return false
			}
		}

		return true
	}

	for _, one := range segments {
		for _, other := range segments {
			contacts, err := cirno.ContactLineToLine(one, other)
			assert.Nil(t, err)
			swapped, err := cirno.ContactLineToLine(other, one)
			assert.Nil(t, err)

			reversedOne, err := cirno.NewLine(one.Q(), one.P())
			assert.Nil(t, err)
			reversedContacts, err := cirno.ContactLineToLine(reversedOne, other)
			assert.Nil(t, err)

			assert.True(t, sameContact(contacts, swapped))
			assert.True(t, sameContact(contacts, reversedContacts))

			hit, err := cirno.IntersectionLineToLine(one, other)
			assert.Nil(t, err)
			swappedHit, err := cirno.IntersectionLineToLine(other, one)
			assert.Nil(t, err)
			reversedHit, err := cirno.IntersectionLineToLine(reversedOne, other)
			assert.Nil(t, err)

			assert.Equal(t, hit, swappedHit)
			assert.Equal(t, hit, reversedHit)

			// Collision and contact must agree.
			assert.Equal(t, hit, len(contacts) > 0)
		}
	}
}

func TestContactLineToLineNoDuplicatePoints(t *testing.T) {
	one, err := cirno.NewLine(cirno.NewVector(0, 0), cirno.NewVector(3, 0))
	assert.Nil(t, err)
	other, err := cirno.NewLine(cirno.NewVector(1, 0), cirno.NewVector(4, 0))
	assert.Nil(t, err)

	contacts, err := cirno.Contact(one, other)
	assert.Nil(t, err)
	assert.Equal(t, len(contacts), 2)

	for i := range contacts {
		for j := i + 1; j < len(contacts); j++ {
			assert.False(t, contacts[i].ApproximatelyEqual(contacts[j]))
		}
	}
}
