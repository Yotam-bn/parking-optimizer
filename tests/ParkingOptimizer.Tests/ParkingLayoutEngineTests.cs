using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class ParkingLayoutEngineTests
{
    private static Polygon2 Rectangle(double width, double height) =>
        new Polygon2(new Vec2[] { new(0, 0), new(width, 0), new(width, height), new(0, height) });

    private static ParkingInput Input(Polygon2 boundary, IReadOnlyList<Obstacle> obstacles, params Opening[] openings) =>
        new ParkingInput(boundary, obstacles, openings, ServiceLevel.Level1, RowLayoutEngine.CandidateAngles(boundary));

    private static readonly Opening BottomTwoWay = new Opening(OpeningKind.TwoWay, new Vec2(30, 0), new Vec2(0, 1));

    [Fact]
    public void TwoWayOpeningIsConnectedAndStallsArePlaced()
    {
        ParkingLayoutResult result = ParkingLayoutEngine.Run(Input(Rectangle(60, 40), Array.Empty<Obstacle>(), BottomTwoWay));

        Assert.Equal(TrafficMode.TwoWay, result.Traffic);
        Assert.Equal(1, result.ConnectedOpenings);
        Assert.True(result.StallCount > 0);
    }

    [Fact]
    public void EntranceAndExitOnlyGiveOneWay()
    {
        Opening entrance = new Opening(OpeningKind.Entrance, new Vec2(15, 0), new Vec2(0, 1));
        Opening exit = new Opening(OpeningKind.Exit, new Vec2(45, 0), new Vec2(0, 1));
        ParkingLayoutResult result = ParkingLayoutEngine.Run(Input(Rectangle(60, 40), Array.Empty<Obstacle>(), entrance, exit));

        Assert.Equal(TrafficMode.OneWay, result.Traffic);
    }

    [Fact]
    public void StallsStayInsideAndDoNotOverlap()
    {
        Polygon2 boundary = Rectangle(60, 40);
        ParkingLayoutResult result = ParkingLayoutEngine.Run(Input(boundary, Array.Empty<Obstacle>(), BottomTwoWay));
        List<BoundingBox> boxes = result.Stalls.Concat(result.ParallelStalls).Select(s => BoundingBox.Of(s.Corners)).ToList();

        Assert.All(boxes, b =>
        {
            Assert.InRange(b.MinX, -1e-6, 60 + 1e-6);
            Assert.InRange(b.MaxX, -1e-6, 60 + 1e-6);
            Assert.InRange(b.MinY, -1e-6, 40 + 1e-6);
            Assert.InRange(b.MaxY, -1e-6, 40 + 1e-6);
        });

        for (int i = 0; i < boxes.Count; i++)
        {
            for (int j = i + 1; j < boxes.Count; j++)
            {
                Assert.False(boxes[i].Inflate(-0.01).Overlaps(boxes[j].Inflate(-0.01)), $"stalls {i} and {j} overlap");
            }
        }
    }

    [Fact]
    public void ColumnIsNeverCoveredByAStall()
    {
        Obstacle column = new Obstacle(ObstacleKind.Column, new BoundingBox(29.5, 19.5, 30.5, 20.5).Corners);
        ParkingLayoutResult result = ParkingLayoutEngine.Run(Input(Rectangle(60, 40), new[] { column }, BottomTwoWay));

        Assert.True(result.StallCount > 0);
        Assert.All(result.Stalls.Concat(result.ParallelStalls), s =>
            Assert.False(BoundingBox.Of(s.Corners).Inflate(-0.01).Overlaps(column.Box)));
    }

    [Fact]
    public void AccessWidthFollowsOpeningType()
    {
        Assert.Equal(5.80, new Opening(OpeningKind.TwoWay, new Vec2(0, 0), new Vec2(0, 1)).AccessWidth, 9);
        Assert.Equal(3.50, new Opening(OpeningKind.Entrance, new Vec2(0, 0), new Vec2(0, 1)).AccessWidth, 9);
        Assert.True(new Opening(OpeningKind.Exit, new Vec2(0, 0), new Vec2(0, 1)).AccessWidth <= ParkingParameters.OpeningDiameter);
    }
}
