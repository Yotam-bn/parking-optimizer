using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Core.Layout;

/// <summary>Rectangle given by its four world corners (counter-clockwise).</summary>
public sealed record LayoutRect(Vec2 A, Vec2 B, Vec2 C, Vec2 D)
{
    public IReadOnlyList<Vec2> Corners => [A, B, C, D];
}

/// <summary>One stall row: chosen stall width, the aisle it faces and its stall count.</summary>
public sealed record RowInfo(double StallWidth, double AisleWidth, int StallCount);

/// <summary>Result of one row layout run.</summary>
public sealed record RowLayoutResult(
    double Angle,
    int StallCount,
    IReadOnlyList<LayoutRect> Stalls,
    IReadOnlyList<LayoutRect> Aisles,
    IReadOnlyList<RowInfo> Rows);
