using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class StallWidthCandidatesTests
{
    [Fact]
    public void TwoWayLevel1KeepsOnlyNonDominatedWidths()
    {
        IReadOnlyList<AisleWidthRow> rows = StallWidthCandidates.Create(ServiceLevel.Level1, 5.8, 4);

        Assert.Equal(new[] { 2.40, 2.45, 2.50 }, rows.Select(r => r.StallWidth).ToArray());
        Assert.All(rows, r => Assert.True(r.AisleWidth >= 5.8 - 1e-9));
    }

    [Fact]
    public void CountIsLimited()
    {
        IReadOnlyList<AisleWidthRow> rows = StallWidthCandidates.Create(ServiceLevel.Level2, 0.0, 2);

        Assert.Equal(2, rows.Count);
    }

    [Fact]
    public void ZeroCountThrows()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => StallWidthCandidates.Create(ServiceLevel.Level1, 0.0, 0));
    }
}
