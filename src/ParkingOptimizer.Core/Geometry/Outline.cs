namespace ParkingOptimizer.Core.Geometry;

/// <summary>A vertex of a polyline loop with the bulge of the segment that starts at it.</summary>
public readonly record struct BulgeVertex2(Vec2 Point, double Bulge);

/// <summary>
/// Outline helpers: convex polygon intersection (separating axes),
/// chaining of line segments into closed loops and R3.0 fillets at
/// re-entrant corners of an aisle outline (port of pk:fillet-loop).
/// </summary>
public static class Outline
{
    /// <summary>True when two convex polygons overlap by more than <paramref name="tolerance"/>.</summary>
    public static bool ConvexOverlap(IReadOnlyList<Vec2> a, IReadOnlyList<Vec2> b, double tolerance = 0.01)
    {
        return !Separated(a, b, tolerance) && !Separated(b, a, tolerance);
    }

    private static bool Separated(IReadOnlyList<Vec2> a, IReadOnlyList<Vec2> b, double tolerance)
    {
        for (int i = 0; i < a.Count; i++)
        {
            Vec2 p = a[i];
            Vec2 q = a[(i + 1) % a.Count];
            double nx = -(q.Y - p.Y);
            double ny = q.X - p.X;
            double length = Math.Sqrt(nx * nx + ny * ny);

            if (length < 1e-12)
            {
                continue;
            }

            nx /= length;
            ny /= length;

            double minA = double.MaxValue, maxA = double.MinValue, minB = double.MaxValue, maxB = double.MinValue;

            foreach (Vec2 v in a)
            {
                double d = v.X * nx + v.Y * ny;
                minA = Math.Min(minA, d);
                maxA = Math.Max(maxA, d);
            }

            foreach (Vec2 v in b)
            {
                double d = v.X * nx + v.Y * ny;
                minB = Math.Min(minB, d);
                maxB = Math.Max(maxB, d);
            }

            if (Math.Min(maxA, maxB) - Math.Max(minA, minB) <= tolerance)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>Chains segments with matching end points into closed loops.</summary>
    public static List<List<Vec2>> ChainLoops(IEnumerable<(Vec2 A, Vec2 B)> segments, double tolerance = 1e-4)
    {
        List<(Vec2 A, Vec2 B)> open = segments.Where(s => Vec2.Distance(s.A, s.B) > tolerance).ToList();
        List<List<Vec2>> loops = new List<List<Vec2>>();

        while (open.Count > 0)
        {
            (Vec2 start, Vec2 current) = open[0];
            open.RemoveAt(0);
            List<Vec2> loop = new List<Vec2> { start };
            bool closed = false;

            while (true)
            {
                if (Vec2.Distance(current, start) <= tolerance)
                {
                    closed = true;
                    break;
                }

                loop.Add(current);
                int hit = open.FindIndex(s => Vec2.Distance(s.A, current) <= tolerance || Vec2.Distance(s.B, current) <= tolerance);

                if (hit < 0)
                {
                    break;
                }

                (Vec2 a, Vec2 b) = open[hit];
                open.RemoveAt(hit);
                current = Vec2.Distance(a, current) <= tolerance ? b : a;
            }

            if (closed && loop.Count >= 3)
            {
                loops.Add(RemoveCollinear(loop));
            }
        }

        return loops;
    }

    private static List<Vec2> RemoveCollinear(List<Vec2> loop)
    {
        List<Vec2> result = new List<Vec2>();
        int n = loop.Count;

        for (int i = 0; i < n; i++)
        {
            Vec2 p = loop[(i + n - 1) % n];
            Vec2 v = loop[i];
            Vec2 q = loop[(i + 1) % n];
            double cross = (v.X - p.X) * (q.Y - v.Y) - (v.Y - p.Y) * (q.X - v.X);

            if (Math.Abs(cross) > 1e-6 * Math.Max(1.0, Vec2.Distance(p, v) * Vec2.Distance(v, q)))
            {
                result.Add(v);
            }
        }

        return result.Count >= 3 ? result : loop;
    }

    /// <summary>
    /// Replaces every re-entrant corner (interior angle above 180 degrees
    /// as seen from the region) by a tangent arc of the given radius.
    /// <paramref name="inside"/> tells whether a point lies in the region.
    /// </summary>
    public static List<BulgeVertex2> FilletLoop(IReadOnlyList<Vec2> loop, Func<Vec2, bool> inside, double radius)
    {
        int n = loop.Count;
        List<BulgeVertex2> result = new List<BulgeVertex2>();

        if (n < 3)
        {
            result.AddRange(loop.Select(p => new BulgeVertex2(p, 0.0)));
            return result;
        }

        Vec2 e0 = loop[0];
        Vec2 e1 = loop[1];
        double len0 = Vec2.Distance(e0, e1);
        Vec2 mid = new Vec2((e0.X + e1.X) / 2.0, (e0.Y + e1.Y) / 2.0);
        Vec2 left = new Vec2(mid.X - (e1.Y - e0.Y) / len0 * 0.05, mid.Y + (e1.X - e0.X) / len0 * 0.05);
        bool interiorLeft = inside(left);

        for (int i = 0; i < n; i++)
        {
            Vec2 p = loop[(i + n - 1) % n];
            Vec2 v = loop[i];
            Vec2 q = loop[(i + 1) % n];
            double l1 = Vec2.Distance(p, v);
            double l2 = Vec2.Distance(v, q);
            Vec2 d1 = new Vec2((v.X - p.X) / l1, (v.Y - p.Y) / l1);
            Vec2 d2 = new Vec2((q.X - v.X) / l2, (q.Y - v.Y) / l2);
            double cross = d1.X * d2.Y - d1.Y * d2.X;
            double dot = d1.X * d2.X + d1.Y * d2.Y;
            bool reflex = interiorLeft ? cross < -1e-9 : cross > 1e-9;

            if (!reflex)
            {
                result.Add(new BulgeVertex2(v, 0.0));
                continue;
            }

            double theta = Math.Atan2(Math.Abs(cross), dot);
            double tangent = radius * Math.Tan(theta / 2.0);
            double limit = 0.5 * Math.Min(l1, l2);

            if (tangent > limit)
            {
                tangent = limit;
            }

            if (tangent < 0.05)
            {
                result.Add(new BulgeVertex2(v, 0.0));
                continue;
            }

            Vec2 t1 = new Vec2(v.X - d1.X * tangent, v.Y - d1.Y * tangent);
            Vec2 t2 = new Vec2(v.X + d2.X * tangent, v.Y + d2.Y * tangent);
            double bulge = Math.Sign(cross) * Math.Tan(theta / 4.0);
            result.Add(new BulgeVertex2(t1, bulge));
            result.Add(new BulgeVertex2(t2, 0.0));
        }

        return result;
    }
}
