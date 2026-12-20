namespace ParkingOptimizer.Core.Geometry;

/// <summary>Axis-aligned bounding box.</summary>
public readonly record struct BoundingBox(double MinX, double MinY, double MaxX, double MaxY)
{
    public double Width => MaxX - MinX;

    public double Height => MaxY - MinY;
}
