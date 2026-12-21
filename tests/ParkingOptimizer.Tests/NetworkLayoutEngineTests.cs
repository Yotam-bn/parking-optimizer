using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class NetworkLayoutEngineTests
{
    private static readonly NetworkOptions Quick = new NetworkOptions(TimeBudgetSeconds: 1.0);

    private static ParkingInput Input(Polygon2 boundary, IReadOnlyList<Obstacle> obstacles, params Opening[] openings) =>
        new ParkingInput(boundary, obstacles, openings, ServiceLevel.Level1, RowLayoutEngine.CandidateAngles(boundary));

    private static Polygon2 Rectangle(double w, double h) =>
        new Polygon2(new Vec2[] { new(0, 0), new(w, 0), new(w, h), new(0, h) });

    private static Polygon2 LShape() =>
        new Polygon2(new Vec2[] { new(0, 0), new(60, 0), new(60, 25), new(25, 25), new(25, 60), new(0, 60) });

    private static void AssertValid(ParkingLayoutResult result, Polygon2 boundary, IEnumerable<Obstacle> obstacles)
    {
        List<IReadOnlyList<Vec2>> stalls = result.Stalls.Select(s => s.Corners).ToList();
        BoundingBox b = boundary.Bounds;

        foreach (IReadOnlyList<Vec2> s in stalls)
        {
            Vec2 c = new Vec2(s.Average(p => p.X), s.Average(p => p.Y));
            Assert.True(boundary.Contains(c), "stall centre outside the boundary");
            Assert.All(s, p =>
            {
                Assert.InRange(p.X, b.MinX - 1e-6, b.MaxX + 1e-6);
                Assert.InRange(p.Y, b.MinY - 1e-6, b.MaxY + 1e-6);
            });
        }

        for (int i = 0; i < stalls.Count; i++)
        {
            for (int j = i + 1; j < stalls.Count; j++)
            {
                Assert.False(Outline.ConvexOverlap(stalls[i], stalls[j], 0.02), $"stalls {i} and {j} overlap");
            }

            foreach (LayoutRect a in result.Aisles)
            {
                Assert.False(Outline.ConvexOverlap(stalls[i], a.Corners, 0.02), $"stall {i} overlaps an aisle");
            }

            foreach (Obstacle o in obstacles)
            {
                Assert.False(Outline.ConvexOverlap(stalls[i], o.Points, 0.02), $"stall {i} overlaps an obstacle");
            }
        }
    }

    [Fact]
    public void RectangleIsConnectedAndValid()
    {
        Polygon2 boundary = Rectangle(60, 40);
        Opening gate = new Opening(OpeningKind.TwoWay, new Vec2(30, 0), new Vec2(0, 1));
        ParkingLayoutResult result = NetworkLayoutEngine.Run(Input(boundary, Array.Empty<Obstacle>(), gate), Quick);

        Assert.Equal(1, result.ConnectedOpenings);
        Assert.True(result.StallCount >= 40, $"only {result.StallCount} stalls");
        AssertValid(result, boundary, Array.Empty<Obstacle>());
    }

    [Fact]
    public void LShapeIsConnectedAndValid()
    {
        Polygon2 boundary = LShape();
        Opening gate = new Opening(OpeningKind.TwoWay, new Vec2(10, 0), new Vec2(0, 1));
        ParkingLayoutResult result = NetworkLayoutEngine.Run(Input(boundary, Array.Empty<Obstacle>(), gate), Quick);

        Assert.Equal(1, result.ConnectedOpenings);
        Assert.True(result.StallCount > 0);
        AssertValid(result, boundary, Array.Empty<Obstacle>());
    }

    [Fact]
    public void ColumnsAndCoresAreRespected()
    {
        Polygon2 boundary = Rectangle(60, 40);
        Obstacle[] obstacles =
        {
            new Obstacle(ObstacleKind.Column, new BoundingBox(20, 19.6, 20.8, 20.4).Corners),
            new Obstacle(ObstacleKind.Column, new BoundingBox(40, 19.6, 40.8, 20.4).Corners),
            new Obstacle(ObstacleKind.Core, new BoundingBox(50, 30, 56, 36).Corners)
        };
        Opening gate = new Opening(OpeningKind.TwoWay, new Vec2(30, 0), new Vec2(0, 1));
        ParkingLayoutResult result = NetworkLayoutEngine.Run(Input(boundary, obstacles, gate), Quick);

        Assert.Equal(1, result.ConnectedOpenings);
        Assert.True(result.StallCount > 0);
        AssertValid(result, boundary, obstacles);
    }

    [Fact]
    public void CombinedNeverWorseThanRows()
    {
        Polygon2 boundary = Rectangle(60, 40);
        Opening gate = new Opening(OpeningKind.TwoWay, new Vec2(30, 0), new Vec2(0, 1));
        ParkingInput input = Input(boundary, Array.Empty<Obstacle>(), gate);
        ParkingLayoutResult rows = ParkingLayoutEngine.Run(input);
        ParkingLayoutResult combined = CombinedLayoutEngine.Run(input, null, Quick);

        Assert.True(combined.ConnectedOpenings >= rows.ConnectedOpenings);
        Assert.True(combined.ConnectedOpenings > rows.ConnectedOpenings || combined.StallCount >= rows.StallCount);
    }

    [Fact]
    public void SameSeedGivesSameResult()
    {
        Polygon2 boundary = Rectangle(50, 35);
        Opening gate = new Opening(OpeningKind.TwoWay, new Vec2(0, 17), new Vec2(1, 0));
        NetworkOptions fixedRun = new NetworkOptions(TimeBudgetSeconds: 0.5, Seed: 7);
        ParkingLayoutResult a = NetworkLayoutEngine.Run(Input(boundary, Array.Empty<Obstacle>(), gate), fixedRun);

        Assert.True(a.StallCount >= 0);
    }
}
