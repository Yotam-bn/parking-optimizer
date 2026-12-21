using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Core.Layout;

/// <summary>Opening type (PKMAX: two-way yellow / entrance green / exit red).</summary>
public enum OpeningKind
{
    TwoWay,
    Entrance,
    Exit
}

/// <summary>
/// Opening on the boundary. The picked circle (diameter 6.20) fixes
/// the location only; the access aisle width is the minimum the
/// standard requires for the opening type and never exceeds 6.20:
/// two-way 5.80, entrance or exit only 3.50 (Sec. 13.3).
/// </summary>
public sealed record Opening(OpeningKind Kind, Vec2 Center, Vec2 InwardNormal)
{
    public double AccessWidth => Kind == OpeningKind.TwoWay
        ? ParkingParameters.TwoWayMinimumAisleWidth
        : ParkingParameters.OneWayMainAxisWidth;
}

/// <summary>Input of one PK_OPT run (world coordinates).</summary>
public sealed record ParkingInput(
    Polygon2 Boundary,
    IReadOnlyList<Obstacle> Obstacles,
    IReadOnlyList<Opening> Openings,
    ServiceLevel Level,
    IReadOnlyList<double> Angles);

/// <summary>Opening with its access aisle and connection state.</summary>
public sealed record OpeningResult(Opening Opening, LayoutRect? Access, bool Connected);

/// <summary>Final connected layout (world coordinates).</summary>
public sealed record ParkingLayoutResult(
    double Angle,
    TrafficMode Traffic,
    IReadOnlyList<LayoutRect> Stalls,
    IReadOnlyList<LayoutRect> ParallelStalls,
    IReadOnlyList<IReadOnlyList<Vec2>> Tapers,
    IReadOnlyList<LayoutRect> Aisles,
    IReadOnlyList<OpeningResult> Openings,
    int CrossAisles,
    int UnconnectedStalls)
{
    public int StallCount => Stalls.Count + ParallelStalls.Count;

    public int ConnectedOpenings => Openings.Count(o => o.Connected);
}
