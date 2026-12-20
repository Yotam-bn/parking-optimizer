namespace ParkingOptimizer.Core.Standards;

/// <summary>
/// Stall-width candidates for the Auto mode (port of the AutoLISP
/// pk:width-cands).
///
/// Each table row gets aisle = max(table aisle, minimum aisle).
/// A row is dominated when a narrower stall needs an aisle that is
/// not wider. The remaining rows are ordered by the width of a
/// double-row module per stall, W * (2 * depth + S), and the best
/// <c>maximumCount</c> rows are returned.
/// </summary>
public static class StallWidthCandidates
{
    private const double Tolerance = 1e-6;

    public static IReadOnlyList<AisleWidthRow> Create(
        ServiceLevel level,
        double minimumAisleWidth,
        int maximumCount)
    {
        if (maximumCount < 1)
        {
            throw new ArgumentOutOfRangeException(nameof(maximumCount), maximumCount, "At least one candidate is required.");
        }

        List<AisleWidthRow> adjusted = AisleWidthTable.Rows(level)
            .Select(row => new AisleWidthRow(row.StallWidth, Math.Max(minimumAisleWidth, row.AisleWidth)))
            .ToList();

        return adjusted
            .Where(row => !adjusted.Any(other =>
                other.StallWidth < row.StallWidth - Tolerance
                && other.AisleWidth <= row.AisleWidth + Tolerance))
            .OrderBy(row => row.StallWidth * (2.0 * ParkingParameters.StallDepth + row.AisleWidth))
            .Take(maximumCount)
            .ToList();
    }
}
