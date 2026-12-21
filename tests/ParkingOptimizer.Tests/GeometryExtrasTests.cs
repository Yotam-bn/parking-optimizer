using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;

namespace ParkingOptimizer.Tests;

public class GeometryExtrasTests
{
    private static readonly Polygon2 Square = new Polygon2(new Vec2[] { new(0, 0), new(10, 0), new(10, 10), new(0, 10) });

    [Fact]
    public void ContainsAndClosestPoint()
    {
        Assert.True(Square.Contains(new Vec2(5, 5)));
        Assert.False(Square.Contains(new Vec2(15, 5)));

        (Vec2 point, int edge, double distance) = Square.ClosestPoint(new Vec2(5, -2));
        Assert.Equal(new Vec2(5, 0), point);
        Assert.Equal(0, edge);
        Assert.Equal(2.0, distance, 9);
    }

    [Fact]
    public void InwardNormalPointsInside()
    {
        Vec2 n = Square.InwardNormal(0, new Vec2(5, 0));
        Assert.Equal(0.0, n.X, 9);
        Assert.Equal(1.0, n.Y, 9);
    }

    [Fact]
    public void MinimumRectangleOfRotatedSquare()
    {
        double c = Math.Cos(Math.PI / 6), s = Math.Sin(Math.PI / 6);
        Vec2[] pts = new Vec2[] { new(0, 0), new(2, 0), new(2, 1), new(0, 1), new(1, 0.5) }
            .Select(p => new Vec2(p.X * c - p.Y * s, p.X * s + p.Y * c)).ToArray();
        IReadOnlyList<Vec2>? rect = ConvexHull.MinimumAreaRectangle(pts);

        Assert.NotNull(rect);
        double area = Vec2.Distance(rect![0], rect[1]) * Vec2.Distance(rect[1], rect[2]);
        Assert.Equal(2.0, area, 6);
    }

    [Fact]
    public void ObstacleXRangeClipsToBand()
    {
        Obstacle triangle = new Obstacle(ObstacleKind.Core, new Vec2[] { new(0, 0), new(10, 0), new(0, 10) });

        Interval? r = triangle.XRange(4, 6);
        Assert.NotNull(r);
        Assert.Equal(0.0, r!.Value.Low, 9);
        Assert.Equal(6.0, r.Value.High, 9);
        Assert.Null(triangle.XRange(11, 12));
    }
}
