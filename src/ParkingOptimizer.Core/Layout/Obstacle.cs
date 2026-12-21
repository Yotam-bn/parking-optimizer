using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Core.Layout;

/// <summary>Obstacle kinds (PKMAX: CORE / MAMAD / COL, plus internal SPINE and GATE).</summary>
public enum ObstacleKind
{
    Core = 0,
    Mamad = 1,
    Column = 2,
    Spine = 3,
    Gate = 4
}

/// <summary>Obstacle outline (closed polygon given by its points).</summary>
public sealed class Obstacle
{
    public Obstacle(ObstacleKind kind, IReadOnlyList<Vec2> points)
    {
        ArgumentNullException.ThrowIfNull(points);

        if (points.Count < 3)
        {
            throw new ArgumentException("An obstacle needs at least three points.", nameof(points));
        }

        Kind = kind;
        Points = points;
        Box = BoundingBox.Of(points);
    }

    public ObstacleKind Kind { get; }

    public IReadOnlyList<Vec2> Points { get; }

    public BoundingBox Box { get; }

    public Obstacle Transform(Func<Vec2, Vec2> map) => new Obstacle(Kind, Points.Select(map).ToList());

    /// <summary>
    /// X-range of the outline between ya and yb, or null when the
    /// outline does not reach the band (port of pk:obs-xr).
    /// </summary>
    public Interval? XRange(double ya, double yb)
    {
        if (Box.MinY >= yb || Box.MaxY <= ya)
        {
            return null;
        }

        if (Box.MinY >= ya && Box.MaxY <= yb)
        {
            return new Interval(Box.MinX, Box.MaxX);
        }

        double lo = double.MaxValue;
        double hi = double.MinValue;
        bool found = false;
        Vec2 p = Points[^1];

        foreach (Vec2 q in Points)
        {
            if (Math.Abs(q.Y - p.Y) < 1e-12)
            {
                if (p.Y > ya && p.Y < yb)
                {
                    lo = Math.Min(lo, Math.Min(p.X, q.X));
                    hi = Math.Max(hi, Math.Max(p.X, q.X));
                    found = true;
                }
            }
            else
            {
                double t1 = (ya - p.Y) / (q.Y - p.Y);
                double t2 = (yb - p.Y) / (q.Y - p.Y);

                if (t1 > t2)
                {
                    (t1, t2) = (t2, t1);
                }

                t1 = Math.Max(t1, 0.0);
                t2 = Math.Min(t2, 1.0);

                if (t2 > t1)
                {
                    double xa = p.X + t1 * (q.X - p.X);
                    double xb = p.X + t2 * (q.X - p.X);
                    lo = Math.Min(lo, Math.Min(xa, xb));
                    hi = Math.Max(hi, Math.Max(xa, xb));
                    found = true;
                }
            }

            p = q;
        }

        return found ? new Interval(lo, hi) : null;
    }
}
