using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Tests;

public class Polygon2Tests
{
    private static Polygon2 LShape() => new Polygon2(new Vec2[]
    {
        new(0, 0), new(20, 0), new(20, 10), new(10, 10), new(10, 20), new(0, 20)
    });

    [Fact]
    public void AreaOfLShape()
    {
        Assert.Equal(300.0, LShape().Area, 6);
    }

    [Fact]
    public void CrossSectionOfLShape()
    {
        Polygon2 polygon = LShape();

        Assert.Equal(new[] { new Interval(0, 20) }, polygon.CrossSection(5));
        Assert.Equal(new[] { new Interval(0, 10) }, polygon.CrossSection(15));
        Assert.Empty(polygon.CrossSection(25));
    }

    [Fact]
    public void ClosingDuplicateIsRemoved()
    {
        Polygon2 polygon = new Polygon2(new Vec2[] { new(0, 0), new(1, 0), new(1, 1), new(0, 0) });

        Assert.Equal(3, polygon.Vertices.Count);
    }

    [Fact]
    public void TooFewVerticesThrows()
    {
        Assert.Throws<ArgumentException>(() => new Polygon2(new Vec2[] { new(0, 0), new(1, 0) }));
    }
}
