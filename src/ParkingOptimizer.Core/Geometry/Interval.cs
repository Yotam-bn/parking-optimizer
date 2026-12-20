namespace ParkingOptimizer.Core.Geometry;

/// <summary>Closed one-dimensional interval [Low, High].</summary>
public readonly record struct Interval(double Low, double High)
{
    public double Length => High - Low;
}
