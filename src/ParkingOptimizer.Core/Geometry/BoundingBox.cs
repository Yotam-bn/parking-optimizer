namespace ParkingOptimizer.Core.Geometry;

/// <summary>Axis-aligned bounding box (also used as a local-frame rectangle).</summary>
public readonly record struct BoundingBox(double MinX, double MinY, double MaxX, double MaxY)
{
    public double Width => MaxX - MinX;

    public double Height => MaxY - MinY;

    public double Area => Width * Height;

    public static BoundingBox Of(IEnumerable<Vec2> points)
    {
        ArgumentNullException.ThrowIfNull(points);

        double minX = double.MaxValue;
        double minY = double.MaxValue;
        double maxX = double.MinValue;
        double maxY = double.MinValue;
        bool any = false;

        foreach (Vec2 p in points)
        {
            any = true;
            minX = Math.Min(minX, p.X);
            minY = Math.Min(minY, p.Y);
            maxX = Math.Max(maxX, p.X);
            maxY = Math.Max(maxY, p.Y);
        }

        return any ? new BoundingBox(minX, minY, maxX, maxY) : new BoundingBox(0, 0, 0, 0);
    }

    /// <summary>True when the open interiors overlap.</summary>
    public bool Overlaps(BoundingBox other) =>
        MinX < other.MaxX && MaxX > other.MinX && MinY < other.MaxY && MaxY > other.MinY;

    public BoundingBox Inflate(double amount) =>
        new BoundingBox(MinX - amount, MinY - amount, MaxX + amount, MaxY + amount);

    public IReadOnlyList<Vec2> Corners =>
        [new Vec2(MinX, MinY), new Vec2(MaxX, MinY), new Vec2(MaxX, MaxY), new Vec2(MinX, MaxY)];
}
