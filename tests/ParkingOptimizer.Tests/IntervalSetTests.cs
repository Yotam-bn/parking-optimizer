using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Tests;

public class IntervalSetTests
{
    [Fact]
    public void IntersectReturnsOverlaps()
    {
        Interval[] a = [new(0, 10), new(20, 30)];
        Interval[] b = [new(5, 25)];

        IReadOnlyList<Interval> result = IntervalSet.Intersect(a, b);

        Assert.Equal(new[] { new Interval(5, 10), new Interval(20, 25) }, result);
    }

    [Fact]
    public void SubtractSplitsInterval()
    {
        IReadOnlyList<Interval> result = IntervalSet.Subtract(new[] { new Interval(0, 10) }, 3, 4);

        Assert.Equal(new[] { new Interval(0, 3), new Interval(4, 10) }, result);
    }

    [Fact]
    public void ShrinkDropsTooShortIntervals()
    {
        IReadOnlyList<Interval> result = IntervalSet.Shrink(new[] { new Interval(0, 1), new Interval(5, 10) }, 0.6);

        Assert.Equal(new[] { new Interval(5.6, 9.4) }, result);
    }

    [Fact]
    public void ContainsAndOverlaps()
    {
        Interval[] set = [new(0, 10)];

        Assert.True(IntervalSet.Contains(set, 2, 8));
        Assert.False(IntervalSet.Contains(set, 8, 12));
        Assert.True(IntervalSet.Overlaps(set, 9, 11));
        Assert.False(IntervalSet.Overlaps(set, 10, 11));
    }
}
