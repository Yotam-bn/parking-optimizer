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

    public BoundingBox Bounds
    {
        get
        {
            double minX = double.MaxValue;
            double minY = double.MaxValue;
            double maxX = double.MinValue;
            double maxY = double.MinValue;

            foreach (Vec2 v in Vertices)
            {
                minX = Math.Min(minX, v.X);
                minY = Math.Min(minY, v.Y);
                maxX = Math.Max(maxX, v.X);
                maxY = Math.Max(maxY, v.Y);
            }

            return new BoundingBox(minX, minY, maxX, maxY);
        }
    }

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
}
