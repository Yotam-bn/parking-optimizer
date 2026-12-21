namespace ParkingOptimizer.Core.Geometry;

/// <summary>Convex hull and minimum-area enclosing rectangle (port of pk:hull / pk:min-rect).</summary>
public static class ConvexHull
{
    public static IReadOnlyList<Vec2> Hull(IEnumerable<Vec2> points)
    {
        ArgumentNullException.ThrowIfNull(points);

        List<Vec2> sorted = points
            .OrderBy(p => p.X)
            .ThenBy(p => p.Y)
            .ToList();

        if (sorted.Count < 3)
        {
            return sorted;
        }

        List<Vec2> lower = new List<Vec2>();

        foreach (Vec2 p in sorted)
        {
            while (lower.Count >= 2 && Cross(lower[^2], lower[^1], p) <= 0.0)
            {
                lower.RemoveAt(lower.Count - 1);
            }

            lower.Add(p);
        }

        List<Vec2> upper = new List<Vec2>();

        for (int i = sorted.Count - 1; i >= 0; i--)
        {
            Vec2 p = sorted[i];

            while (upper.Count >= 2 && Cross(upper[^2], upper[^1], p) <= 0.0)
            {
                upper.RemoveAt(upper.Count - 1);
            }

            upper.Add(p);
        }

        lower.RemoveAt(lower.Count - 1);
        upper.RemoveAt(upper.Count - 1);
        lower.AddRange(upper);
        return lower;
    }

    /// <summary>Minimum-area rectangle aligned with one hull edge, or null for degenerate input.</summary>
    public static IReadOnlyList<Vec2>? MinimumAreaRectangle(IEnumerable<Vec2> points)
    {
        IReadOnlyList<Vec2> hull = Hull(points);

        if (hull.Count < 3)
        {
            return null;
        }

        double bestArea = double.MaxValue;
        Vec2[]? best = null;

        for (int i = 0; i < hull.Count; i++)
        {
            Vec2 p = hull[i];
            Vec2 q = hull[(i + 1) % hull.Count];

            if (Vec2.Distance(p, q) < 1e-4)
            {
                continue;
            }

            double angle = Math.Atan2(q.Y - p.Y, q.X - p.X);
            double c = Math.Cos(angle);
            double s = Math.Sin(angle);
            double u0 = double.MaxValue, u1 = double.MinValue, v0 = double.MaxValue, v1 = double.MinValue;

            foreach (Vec2 h in hull)
            {
                double u = h.X * c + h.Y * s;
                double v = h.Y * c - h.X * s;
                u0 = Math.Min(u0, u);
                u1 = Math.Max(u1, u);
                v0 = Math.Min(v0, v);
                v1 = Math.Max(v1, v);
            }

            double area = (u1 - u0) * (v1 - v0);

            if (area < bestArea)
            {
                bestArea = area;
                best =
                [
                    new Vec2(u0 * c - v0 * s, u0 * s + v0 * c),
                    new Vec2(u1 * c - v0 * s, u1 * s + v0 * c),
                    new Vec2(u1 * c - v1 * s, u1 * s + v1 * c),
                    new Vec2(u0 * c - v1 * s, u0 * s + v1 * c)
                ];
            }
        }

        return best;
    }

    private static double Cross(Vec2 o, Vec2 a, Vec2 b) =>
        (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
}
