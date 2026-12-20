using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class ParkingParametersTests
{
    [Fact]
    public void TwoWayRaisesAisleToMinimum()
    {
        ParkingParameters p = ParkingParameters.Create(ServiceLevel.Level2, 2.50, TrafficMode.TwoWay);

        Assert.Equal(5.80, p.AisleWidth, 6);
        Assert.Equal(5.80, p.MainAxisWidth, 6);
        Assert.Equal(5.80, p.ParallelAisleWidth, 6);
    }

    [Fact]
    public void TwoWayKeepsWiderTableAisle()
    {
        ParkingParameters p = ParkingParameters.Create(ServiceLevel.Level1, 2.40, TrafficMode.TwoWay);

        Assert.Equal(6.20, p.AisleWidth, 6);
    }

    [Fact]
    public void OneWayUsesTableAndNarrowMainAxis()
    {
        ParkingParameters p = ParkingParameters.Create(ServiceLevel.Level2, 2.50, TrafficMode.OneWay);

        Assert.Equal(5.25, p.AisleWidth, 6);
        Assert.Equal(3.50, p.MainAxisWidth, 6);
        Assert.Equal(3.50, p.ParallelAisleWidth, 6);
    }

    [Fact]
    public void Level3ParallelValues()
    {
        ParkingParameters p = ParkingParameters.Create(ServiceLevel.Level3, 2.50, TrafficMode.OneWay);

        Assert.Equal(2.20, p.ParallelStallWidth, 6);
        Assert.Equal(3.00, p.ParallelAisleWidth, 6);
        Assert.Equal(1.00, p.ColumnClearance, 6);
    }

    [Fact]
    public void WallOffsetFollowsSection91()
    {
        ParkingParameters p = ParkingParameters.Create(ServiceLevel.Level1, 2.60, TrafficMode.TwoWay);

        Assert.Equal(0.40, p.WallOffset, 6);
        Assert.Equal(0.50, p.ColumnClearance, 6);
    }
}
