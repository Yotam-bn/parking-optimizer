namespace ParkingOptimizer.Core.Standards;

/// <summary>
/// Geometric parameters of one layout run, derived from the
/// service level, the perpendicular stall width and the traffic mode.
///
/// Sources (guidelines 2000):
///   Table 3   - aisle width vs. stall width
///   Sec. 4.1  - perpendicular stall depth 5.00
///   Sec. 6    - parallel stalls 6.00 x 2.50, aisle 3.50
///               (service level 3: width 2.20, aisle 3.00)
///   Sec. 9.1  - wall / column offset e = (W - 1.80) / 2
///   Sec. 9.2  - rear strip 1.20
///   Table 8   - column face distance from aisle 0.50 / 0.75 / 1.00
///   Sec. 13.3 - main axis: two-way >= 5.80, one-way >= 3.50,
///               +0.30 per side along a wall
/// </summary>
public sealed record ParkingParameters
{
    public const double StallDepth = 5.0;
    public const double RearStrip = 1.2;
    public const double ParallelStallLength = 6.0;
    public const double ParallelTaperLength = 2.0;
    public const double TwoWayMinimumAisleWidth = 5.8;
    public const double OneWayMainAxisWidth = 3.5;
    public const double MainAxisWallClearance = 0.3;
    public const double MinimumInnerRadius = 3.0;
    public const double OpeningDiameter = 6.2;

    private const double VehicleWidth = 1.8;

    public required ServiceLevel Level { get; init; }

    public required TrafficMode Traffic { get; init; }

    /// <summary>Perpendicular stall width W.</summary>
    public required double StallWidth { get; init; }

    /// <summary>Aisle width S between perpendicular stall rows.</summary>
    public required double AisleWidth { get; init; }

    /// <summary>Wall / column offset e = (W - 1.80) / 2.</summary>
    public required double WallOffset { get; init; }

    /// <summary>Column face distance from the aisle (Table 8).</summary>
    public required double ColumnClearance { get; init; }

    /// <summary>Parallel stall width P.</summary>
    public required double ParallelStallWidth { get; init; }

    /// <summary>Aisle width beside parallel stalls.</summary>
    public required double ParallelAisleWidth { get; init; }

    /// <summary>Main (cross) axis width.</summary>
    public required double MainAxisWidth { get; init; }

    /// <summary>Wall / column offset e = (W - 1.80) / 2 (Sec. 9.1).</summary>
    public static double WallOffsetFor(double stallWidth) => (stallWidth - VehicleWidth) / 2.0;

    public static ParkingParameters Create(ServiceLevel level, double stallWidth, TrafficMode traffic)
    {
        double tableAisle = AisleWidthTable.AisleWidthFor(level, stallWidth);
        bool twoWay = traffic == TrafficMode.TwoWay;
        bool level3 = level == ServiceLevel.Level3;

        return new ParkingParameters
        {
            Level = level,
            Traffic = traffic,
            StallWidth = stallWidth,
            AisleWidth = twoWay ? Math.Max(TwoWayMinimumAisleWidth, tableAisle) : tableAisle,
            WallOffset = WallOffsetFor(stallWidth),
            ColumnClearance = level switch
            {
                ServiceLevel.Level1 => 0.50,
                ServiceLevel.Level2 => 0.75,
                _ => 1.00
            },
            ParallelStallWidth = level3 ? 2.2 : 2.5,
            ParallelAisleWidth = twoWay ? TwoWayMinimumAisleWidth : (level3 ? 3.0 : 3.5),
            MainAxisWidth = twoWay ? TwoWayMinimumAisleWidth : OneWayMainAxisWidth
        };
    }
}
