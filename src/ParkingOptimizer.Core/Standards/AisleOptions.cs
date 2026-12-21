namespace ParkingOptimizer.Core.Standards;

/// <summary>
/// One admissible aisle width and the narrowest perpendicular stall
/// width that may be used with it. Table 3: a wider stall needs a
/// narrower aisle, so every stall at least this wide is also
/// admissible along this aisle.
/// </summary>
public readonly record struct AisleOption(double AisleWidth, double MinimumStallWidth);

/// <summary>
/// Aisle options for the stall / aisle width optimization.
/// Each Table 3 row gives aisle = max(table aisle, minimum aisle);
/// the minimum is 5.80 for two-way traffic (Sec. 13.3). Rows that end
/// with the same aisle are merged and keep the narrowest stall width,
/// because the narrowest stall gives the most stalls on any length.
/// </summary>
public static class AisleOptions
{
    private const double Tolerance = 1e-9;

    public static IReadOnlyList<AisleOption> Create(ServiceLevel level, TrafficMode traffic)
    {
        double minimumAisle = traffic == TrafficMode.TwoWay ? ParkingParameters.TwoWayMinimumAisleWidth : 0.0;
        List<AisleOption> result = new List<AisleOption>();

        foreach (AisleWidthRow row in AisleWidthTable.Rows(level))
        {
            double aisle = Math.Max(minimumAisle, row.AisleWidth);

            if (!result.Any(o => Math.Abs(o.AisleWidth - aisle) < Tolerance))
            {
                result.Add(new AisleOption(aisle, row.StallWidth));
            }
        }

        return result;
    }
}
