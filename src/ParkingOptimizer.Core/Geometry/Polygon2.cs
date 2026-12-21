namespace ParkingOptimizer.Core.Geometry;

/// <summary>
/// Simple closed polygon (boundary of the parking area).
/// Consecutive duplicate vertices and a repeated closing vertex are
/// removed.
/// </summary>
public sealed class Polygon2
{
    private const double DuplicateTolerance = 1e-9;

    public Polygon2(IEnumerable<Vec2> vertices)
    {
        ArgumentNullException.ThrowIfNull(vertices);

        List<Vec2> cleaned = new List<Vec2>();

        foreach (Vec2 vertex in vertices)
        {
            if (cleaned.Count == 0 || Vec2.Distance(cleaned[^1], vertex) > DuplicateTolerance)
            {
                cleaned.Add(vertex);
            }
        }

        if (cleaned.Count > 1 && Vec2.Distance(cleaned[0], cleaned[^1]) <= DuplicateTolerance)
        {
            cleaned.RemoveAt(cleaned.Count - 1);
        }

        if (cleaned.Count < 3)
        {
            throw new ArgumentException("A polygon requires at least three distinct vertices.", nameof(vertices));
        }

        Vertices = cleaned;
    }

    public IReadOnlyList<Vec2> Vertices { get; }

    public double Area
    {
        get
        {
            double sum = 0.0;
            int count = Vertices.Count;

            for (int i = 0; i < count; i++)
            {
                Vec2 p = Vertices[i];
                Vec2 q = Vertices[(i + 1) % count];
                sum += p.X * q.Y - q.X * p.Y;
            }

            return Math.Abs(sum) / 2.0;
        }
    }

    public BoundingBox Bounds => BoundingBox.Of(Vertices);

    /// <summary>
    /// Horizontal cross section at <paramref name="y"/>: the sorted
    /// x-intervals inside the polygon (port of pk:xsec).
    /// </summary>
    public IReadOnlyList<Interval> CrossSection(double y)
    {
        List<double> xs = new List<double>();
        int count = Vertices.Count;

        for (int i = 0; i < count; i++)
        {
            Vec2 p = Vertices[i];
            Vec2 q = Vertices[(i + 1) % count];

            if ((p.Y <= y && y < q.Y) || (q.Y <= y && y < p.Y))
            {
                xs.Add(p.X + (y - p.Y) * (q.X - p.X) / (q.Y - p.Y));
            }
        }

        xs.Sort();

        List<Interval> result = new List<Interval>();

        for (int k = 0; k + 1 < xs.Count; k += 2)
        {
            if (xs[k + 1] - xs[k] > DuplicateTolerance)
            {
                result.Add(new Interval(xs[k], xs[k + 1]));
            }
        }

        return result;
    }

    /// <summary>Even-odd point in polygon test.</summary>
    public bool Contains(Vec2 point)
    {
        bool inside = false;
        int count = Vertices.Count;

        for (int i = 0, j = count - 1; i < count; j = i++)
        {
            Vec2 a = Vertices[i];
            Vec2 b = Vertices[j];

            if ((a.Y > point.Y) != (b.Y > point.Y)
                && point.X < (b.X - a.X) * (point.Y - a.Y) / (b.Y - a.Y) + a.X)
            {
                inside = !inside;
            }
        }

        return inside;
    }

    /// <summary>Closest point on the boundary, the edge it lies on and its distance.</summary>
    public (Vec2 Point, int Edge, double Distance) ClosestPoint(Vec2 point)
    {
        Vec2 best = Vertices[0];
        int bestEdge = 0;
        double bestDistance = double.MaxValue;
        int count = Vertices.Count;

        for (int i = 0; i < count; i++)
        {
            Vec2 a = Vertices[i];
            Vec2 b = Vertices[(i + 1) % count];
            double dx = b.X - a.X;
            double dy = b.Y - a.Y;
            double lengthSquared = dx * dx + dy * dy;
            double t = lengthSquared > 0.0 ? ((point.X - a.X) * dx + (point.Y - a.Y) * dy) / lengthSquared : 0.0;
            t = Math.Clamp(t, 0.0, 1.0);
            Vec2 candidate = new Vec2(a.X + t * dx, a.Y + t * dy);
            double distance = Vec2.Distance(candidate, point);

            if (distance < bestDistance)
            {
                best = candidate;
                bestEdge = i;
                bestDistance = distance;
            }
        }

        return (best, bestEdge, bestDistance);
    }

    /// <summary>Unit normal of an edge pointing into the polygon.</summary>
    public Vec2 InwardNormal(int edge, Vec2 onEdge)
    {
        int count = Vertices.Count;
        Vec2 a = Vertices[((edge % count) + count) % count];
        Vec2 b = Vertices[(edge + 1) % count];
        double length = Vec2.Distance(a, b);

        if (length <= 0.0)
        {
            return new Vec2(0.0, 1.0);
        }

        double tx = (b.X - a.X) / length;
        double ty = (b.Y - a.Y) / length;
        Vec2 normal = new Vec2(-ty, tx);
        Vec2 probe = new Vec2(onEdge.X + 0.5 * normal.X, onEdge.Y + 0.5 * normal.Y);

        return Contains(probe) ? normal : new Vec2(ty, -tx);
    }
}
