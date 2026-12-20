using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Core.Layout;

/// <summary>
/// Horizontal strips of a local-frame polygon on a regular y-grid
/// (port of pk:prep-boundary / pk:bfree).
///
/// Free(k0, k1) returns the x-intervals that are inside the polygon
/// for every y between grid lines k0 and k1. The boundary edges are
/// straight between vertices, so the intersection of the cross
/// sections at both ends and at every vertex level in between is used.
/// </summary>
public sealed class StripField
{
    private const double Probe = 1e-4;

    private readonly Polygon2 polygon;
    private readonly IReadOnlyList<Interval>[] sectionAbove;
    private readonly IReadOnlyList<Interval>[] sectionBelow;
    private readonly double[] vertexLevels;

    public StripField(Polygon2 localPolygon, double step)
    {
        ArgumentNullException.ThrowIfNull(localPolygon);

        if (!(step > 0.0))
        {
            throw new ArgumentOutOfRangeException(nameof(step), step, "Grid step must be positive.");
        }

        polygon = localPolygon;
        Step = step;

        BoundingBox bounds = localPolygon.Bounds;
        Y0 = bounds.MinY;
        MinX = bounds.MinX;
        MaxX = bounds.MaxX;
        K = (int)Math.Ceiling(bounds.Height / step - 1e-6);

        sectionAbove = new IReadOnlyList<Interval>[K + 1];
        sectionBelow = new IReadOnlyList<Interval>[K + 1];

        for (int k = 0; k <= K; k++)
        {
            sectionAbove[k] = localPolygon.CrossSection(Y(k) + Probe);
            sectionBelow[k] = localPolygon.CrossSection(Y(k) - Probe);
        }

        vertexLevels = localPolygon.Vertices.Select(v => v.Y).Distinct().OrderBy(y => y).ToArray();
    }

    public double Step { get; }

    public double Y0 { get; }

    public double MinX { get; }

    public double MaxX { get; }

    /// <summary>Index of the last grid line.</summary>
    public int K { get; }

    public double Y(int k) => Y0 + k * Step;

    public int StepsFor(double length) => (int)Math.Ceiling(length / Step - 1e-6);

    public IReadOnlyList<Interval> Free(int k0, int k1)
    {
        if (k0 < 0 || k1 > K || k1 <= k0)
        {
            return Array.Empty<Interval>();
        }

        IReadOnlyList<Interval> result = IntervalSet.Intersect(sectionAbove[k0], sectionBelow[k1]);
        double low = Y(k0) + Probe;
        double high = Y(k1) - Probe;

        foreach (double level in vertexLevels)
        {
            if (result.Count == 0 || level >= high)
            {
                break;
            }

            if (level > low)
            {
                result = IntervalSet.Intersect(result, polygon.CrossSection(level - Probe));
                result = IntervalSet.Intersect(result, polygon.CrossSection(level + Probe));
            }
        }

        return result;
    }

    /// <summary>Free(k, k + height) for every k.</summary>
    public IReadOnlyList<Interval>[] FreeForAll(int height)
    {
        IReadOnlyList<Interval>[] result = new IReadOnlyList<Interval>[K + 1];

        for (int k = 0; k <= K; k++)
        {
            result[k] = Free(k, k + height);
        }

        return result;
    }
}
