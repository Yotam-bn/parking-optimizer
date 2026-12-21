using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Tests;

public class OutlineTests
{
    [Fact]
    public void ConvexOverlapDetectsTouchingAsSeparate()
    {
        Vec2[] a = { new(0, 0), new(1, 0), new(1, 1), new(0, 1) };
        Vec2[] b = { new(1, 0), new(2, 0), new(2, 1), new(1, 1) };
        Vec2[] c = { new(0.5, 0.5), new(1.5, 0.5), new(1.5, 1.5), new(0.5, 1.5) };

        Assert.False(Outline.ConvexOverlap(a, b));
        Assert.True(Outline.ConvexOverlap(a, c));
    }

    [Fact]
    public void ChainLoopsBuildsSquare()
    {
        (Vec2, Vec2)[] segments =
        {
            (new Vec2(0, 0), new Vec2(10, 0)),
            (new Vec2(10, 10), new Vec2(10, 0)),
            (new Vec2(10, 10), new Vec2(0, 10)),
            (new Vec2(0, 10), new Vec2(0, 0))
        };

        List<List<Vec2>> loops = Outline.ChainLoops(segments);

        Assert.Single(loops);
        Assert.Equal(4, loops[0].Count);
    }

    [Fact]
    public void LShapedAisleGetsOneArcAtTheInnerCorner()
    {
        // union of a horizontal and a vertical aisle (6 m wide)
        List<Vec2> loop = new List<Vec2> { new(0, 0), new(30, 0), new(30, 6), new(6, 6), new(6, 30), new(0, 30) };
        Polygon2 shape = new Polygon2(loop);

        List<BulgeVertex2> result = Outline.FilletLoop(loop, shape.Contains, 3.0);

        Assert.Equal(7, result.Count);
        BulgeVertex2 arc = Assert.Single(result, v => Math.Abs(v.Bulge) > 1e-9);
        Assert.Equal(Math.Tan(Math.PI / 8.0), Math.Abs(arc.Bulge), 6);
        Assert.Equal(new Vec2(9, 6), arc.Point);
    }
}
