using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Core.Layout;

/// <summary>
/// Rotated frame in which parking rows run along the local x-axis.
/// Local = rotate(-Angle) about Origin.
/// </summary>
public readonly record struct LocalFrame(Vec2 Origin, double Angle)
{
    public Vec2 ToLocal(Vec2 point)
    {
        double c = Math.Cos(Angle);
        double s = Math.Sin(Angle);
        double dx = point.X - Origin.X;
        double dy = point.Y - Origin.Y;
        return new Vec2(dx * c + dy * s, dy * c - dx * s);
    }

    public Vec2 ToWorld(Vec2 point)
    {
        double c = Math.Cos(Angle);
        double s = Math.Sin(Angle);
        return new Vec2(
            Origin.X + point.X * c - point.Y * s,
            Origin.Y + point.X * s + point.Y * c);
    }
}
