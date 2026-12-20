namespace ParkingOptimizer.Core.Standards;

/// <summary>
/// One row of Table 3: perpendicular stall width and the
/// required aisle width.
/// </summary>
public readonly record struct AisleWidthRow(double StallWidth, double AisleWidth);

/// <summary>
/// Table 3 of the parking design guidelines: aisle width as a
/// function of the perpendicular (90 degree) stall width, per
/// service level.
/// </summary>
public static class AisleWidthTable
{
    private const double Tolerance = 1e-6;

    private static readonly AisleWidthRow[] Level1Rows =
    [
        new(2.40, 6.20), new(2.45, 6.00), new(2.50, 5.80), new(2.55, 5.65),
        new(2.60, 5.50), new(2.65, 5.35), new(2.70, 5.20), new(2.75, 5.10),
        new(2.80, 4.95), new(2.85, 4.85), new(2.90, 4.75), new(2.95, 4.60),
        new(3.00, 4.50)
    ];

    private static readonly AisleWidthRow[] Level2Rows =
    [
        new(2.30, 5.90), new(2.35, 5.75), new(2.40, 5.60), new(2.45, 5.40),
        new(2.50, 5.25), new(2.55, 5.10), new(2.60, 4.95), new(2.65, 4.85),
        new(2.70, 4.70), new(2.75, 4.60), new(2.80, 4.45), new(2.85, 4.35),
        new(2.90, 4.25), new(2.95, 4.15), new(3.00, 4.05)
    ];

    private static readonly AisleWidthRow[] Level3Rows =
    [
        new(2.30, 5.20), new(2.35, 5.00), new(2.40, 4.85), new(2.45, 4.75),
        new(2.50, 4.60), new(2.55, 4.50), new(2.60, 4.40), new(2.65, 4.30),
        new(2.70, 4.20), new(2.75, 4.10), new(2.80, 4.00), new(2.85, 3.90),
        new(2.90, 3.85), new(2.95, 3.80), new(3.00, 3.75)
    ];

    public static IReadOnlyList<AisleWidthRow> Rows(ServiceLevel level) => level switch
    {
        ServiceLevel.Level1 => Level1Rows,
        ServiceLevel.Level2 => Level2Rows,
        ServiceLevel.Level3 => Level3Rows,
        _ => throw new ArgumentOutOfRangeException(nameof(level), level, "Unknown service level.")
    };

    public static double MinimumStallWidth(ServiceLevel level) => Rows(level)[0].StallWidth;

    public static double MaximumStallWidth(ServiceLevel level) => Rows(level)[^1].StallWidth;

    /// <summary>
    /// Returns the aisle width of the last table row whose stall
    /// width does not exceed the requested width (no interpolation,
    /// identical to the AutoLISP pk:aisle-for).
    /// </summary>
    public static double AisleWidthFor(ServiceLevel level, double stallWidth)
    {
        IReadOnlyList<AisleWidthRow> rows = Rows(level);

        if (double.IsNaN(stallWidth)
            || stallWidth < rows[0].StallWidth - Tolerance
            || stallWidth > rows[^1].StallWidth + Tolerance)
        {
            throw new ArgumentOutOfRangeException(
                nameof(stallWidth),
                stallWidth,
                $"Stall width must be between {rows[0].StallWidth:0.00} and {rows[^1].StallWidth:0.00} m for {level}.");
        }

        double aisleWidth = rows[0].AisleWidth;

        foreach (AisleWidthRow row in rows)
        {
            if (row.StallWidth <= stallWidth + Tolerance)
            {
                aisleWidth = row.AisleWidth;
            }
        }

        return aisleWidth;
    }
}
