using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class RowLayoutEngineTests
{
    private static readonly ParkingParameters Level1TwoWay =
        ParkingParameters.Create(ServiceLevel.Level1, 2.40, TrafficMode.TwoWay);

    private static Polygon2 Rectangle(double width, double height, double angle)
    {
        LocalFrame frame = new LocalFrame(new Vec2(100.0, 200.0), angle);
        Vec2[] local = [new(0, 0), new(width, 0), new(width, height), new(0, height)];
        return new Polygon2(local.Select(frame.ToWorld));
    }

    [Fact]
    public void DoubleRowModuleFitsExactly()
    {
        // 16.20 = 5.00 + 6.20 + 5.00 ; (50 - 2 x 0.30) / 2.40 = 20.58 -> 20 per row
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 16.2, 0.0), Level1TwoWay, 0.0);

        Assert.Equal(40, result.StallCount);
        Assert.Single(result.Aisles);
    }

    [Fact]
    public void RotatedBoundaryWithMatchingAngleGivesSameCount()
    {
        double angle = 30.0 * Math.PI / 180.0;

        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 16.2, angle), Level1TwoWay, angle);

        Assert.Equal(40, result.StallCount);
    }

    [Fact]
    public void TooNarrowBoundaryHasNoStalls()
    {
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 10.0, 0.0), Level1TwoWay, 0.0);

        Assert.Equal(0, result.StallCount);
    }

    [Fact]
    public void StallsLieInsideTheBoundary()
    {
        Polygon2 boundary = Rectangle(40.0, 30.0, 0.0);
        RowLayoutResult result = RowLayoutEngine.Run(boundary, Level1TwoWay, 0.0);
        BoundingBox b = boundary.Bounds;

        Assert.True(result.StallCount > 0);
        Assert.All(result.Stalls.SelectMany(s => s.Corners), p =>
        {
            Assert.InRange(p.X, b.MinX - 1e-6, b.MaxX + 1e-6);
            Assert.InRange(p.Y, b.MinY - 1e-6, b.MaxY + 1e-6);
        });
    }

    [Fact]
    public void RectangleHasTwoCandidateAngles()
    {
        IReadOnlyList<double> angles = RowLayoutEngine.CandidateAngles(Rectangle(50.0, 20.0, 0.0));

        Assert.Equal(2, angles.Count);
        Assert.Equal(0.0, angles[0], 9);
        Assert.Equal(Math.PI / 2.0, angles[1], 9);
    }
}
