namespace ParkingOptimizer.Core.Geometry;

/// <summary>Two-dimensional point or vector in metres.</summary>
public readonly record struct Vec2(double X, double Y)
{
    public static double Distance(Vec2 a, Vec2 b)
    {
        double dx = b.X - a.X;
        double dy = b.Y - a.Y;
        return Math.Sqrt(dx * dx + dy * dy);
    }
}
