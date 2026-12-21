using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class RowLayoutEngineTests
{
    private const ServiceLevel Level = ServiceLevel.Level1;
    private const TrafficMode Traffic = TrafficMode.TwoWay;

    private static Polygon2 Rectangle(double width, double height, double angle)
    {
        LocalFrame frame = new LocalFrame(new Vec2(100.0, 200.0), angle);
        Vec2[] local = [new(0, 0), new(width, 0), new(width, height), new(0, height)];
        return new Polygon2(local.Select(frame.ToWorld));
    }

    [Fact]
    public void WideModuleUsesWidestStallWithSameCount()
    {
        // 16.20 = 5.00 + 6.20 + 5.00 -> aisle 6.20 (Wmin 2.40):
        // (50 - 2 x 0.30) / 2.40 = 20.58 -> 20 per row.
        // 2.45: (50 - 2 x 0.325) / 2.45 = 20.14 -> still 20  -> rows use 2.45.
        // 2.50: (50 - 2 x 0.35) / 2.50 = 19.72 -> 19         -> rejected.
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 16.2, 0.0), Level, Traffic, 0.0);

        Assert.Equal(40, result.StallCount);
        Assert.Single(result.Aisles);
        Assert.Equal(2, result.Rows.Count);
        Assert.All(result.Rows, row =>
        {
            Assert.Equal(2.45, row.StallWidth, 9);
            Assert.Equal(6.20, row.AisleWidth, 9);
            Assert.Equal(20, row.StallCount);
        });
    }

    [Fact]
    public void NarrowDepthSelectsNarrowerAisle()
    {
        // 15.80 fits only aisle 5.80 (Wmin 2.50): 19 per row.
        // 2.55 keeps 19 (19.31), 2.60 gives 18 (18.92) -> rows use 2.55.
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 15.8, 0.0), Level, Traffic, 0.0);

        Assert.Equal(38, result.StallCount);
        Assert.All(result.Rows, row =>
        {
            Assert.Equal(2.55, row.StallWidth, 9);
            Assert.Equal(5.80, row.AisleWidth, 9);
        });
    }

    [Fact]
    public void DrawnStallWidthMatchesRowWidth()
    {
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 15.8, 0.0), Level, Traffic, 0.0);

        Assert.All(result.Stalls, s => Assert.Equal(2.55, Vec2.Distance(s.A, s.B), 6));
    }

    [Fact]
    public void RowsNeverNeedWiderAisleThanProvided()
    {
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(73.0, 47.0, 0.0), Level, Traffic, 0.0);

        Assert.True(result.StallCount > 0);
        Assert.All(result.Rows, row =>
        {
            double required = Math.Max(ParkingParameters.TwoWayMinimumAisleWidth, AisleWidthTable.AisleWidthFor(Level, row.StallWidth));
            Assert.True(required <= row.AisleWidth + 1e-9);
        });
        Assert.Equal(result.StallCount, result.Rows.Sum(r => r.StallCount));
    }

    [Fact]
    public void RotatedBoundaryWithMatchingAngleGivesSameCount()
    {
        double angle = 30.0 * Math.PI / 180.0;
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 16.2, angle), Level, Traffic, angle);

        Assert.Equal(40, result.StallCount);
    }

    [Fact]
    public void TooNarrowBoundaryHasNoStalls()
    {
        RowLayoutResult result = RowLayoutEngine.Run(Rectangle(50.0, 10.0, 0.0), Level, Traffic, 0.0);

        Assert.Equal(0, result.StallCount);
        Assert.Empty(result.Rows);
    }

    [Fact]
    public void StallsLieInsideTheBoundary()
    {
        Polygon2 boundary = Rectangle(40.0, 30.0, 0.0);
        RowLayoutResult result = RowLayoutEngine.Run(boundary, Level, Traffic, 0.0);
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
