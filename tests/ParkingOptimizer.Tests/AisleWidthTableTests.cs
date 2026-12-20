using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Tests;

public class AisleWidthTableTests
{
    [Theory]
    [InlineData(ServiceLevel.Level1, 2.40, 6.20)]
    [InlineData(ServiceLevel.Level1, 2.50, 5.80)]
    [InlineData(ServiceLevel.Level1, 3.00, 4.50)]
    [InlineData(ServiceLevel.Level2, 2.30, 5.90)]
    [InlineData(ServiceLevel.Level2, 2.50, 5.25)]
    [InlineData(ServiceLevel.Level3, 2.50, 4.60)]
    [InlineData(ServiceLevel.Level3, 3.00, 3.75)]
    public void ExactRowsReturnTableValue(ServiceLevel level, double stallWidth, double expectedAisle)
    {
        Assert.Equal(expectedAisle, AisleWidthTable.AisleWidthFor(level, stallWidth), 6);
    }

    [Fact]
    public void IntermediateWidthUsesLowerRow()
    {
        Assert.Equal(5.80, AisleWidthTable.AisleWidthFor(ServiceLevel.Level1, 2.52), 6);
    }

    [Theory]
    [InlineData(ServiceLevel.Level1, 2.30)]
    [InlineData(ServiceLevel.Level2, 3.10)]
    [InlineData(ServiceLevel.Level3, double.NaN)]
    public void OutOfRangeWidthThrows(ServiceLevel level, double stallWidth)
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => AisleWidthTable.AisleWidthFor(level, stallWidth));
    }

    [Fact]
    public void RangesMatchTable()
    {
        Assert.Equal(2.40, AisleWidthTable.MinimumStallWidth(ServiceLevel.Level1), 6);
        Assert.Equal(2.30, AisleWidthTable.MinimumStallWidth(ServiceLevel.Level2), 6);
        Assert.Equal(3.00, AisleWidthTable.MaximumStallWidth(ServiceLevel.Level3), 6);
    }
}
