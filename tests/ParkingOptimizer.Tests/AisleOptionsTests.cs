using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class AisleOptionsTests
{
    [Fact]
    public void Level1TwoWayHasThreeAisles()
    {
        IReadOnlyList<AisleOption> options = AisleOptions.Create(ServiceLevel.Level1, TrafficMode.TwoWay);

        Assert.Equal(new[] { 6.20, 6.00, 5.80 }, options.Select(o => o.AisleWidth).ToArray());
        Assert.Equal(new[] { 2.40, 2.45, 2.50 }, options.Select(o => o.MinimumStallWidth).ToArray());
    }

    [Fact]
    public void Level2TwoWayMergesRowsAtMinimumAisle()
    {
        IReadOnlyList<AisleOption> options = AisleOptions.Create(ServiceLevel.Level2, TrafficMode.TwoWay);

        Assert.Equal(new[] { 5.90, 5.80 }, options.Select(o => o.AisleWidth).ToArray());
        Assert.Equal(new[] { 2.30, 2.35 }, options.Select(o => o.MinimumStallWidth).ToArray());
    }

    [Fact]
    public void Level1OneWayKeepsEveryTableRow()
    {
        IReadOnlyList<AisleOption> options = AisleOptions.Create(ServiceLevel.Level1, TrafficMode.OneWay);

        Assert.Equal(13, options.Count);
        Assert.Equal(new AisleOption(6.20, 2.40), options[0]);
        Assert.Equal(new AisleOption(4.50, 3.00), options[^1]);
    }

    [Fact]
    public void WallOffsetFollowsSection91()
    {
        Assert.Equal(0.30, ParkingParameters.WallOffsetFor(2.40), 9);
        Assert.Equal(0.375, ParkingParameters.WallOffsetFor(2.55), 9);
    }
}
