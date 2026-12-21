using Autodesk.AutoCAD.EditorInput;
using Autodesk.AutoCAD.Geometry;
using Autodesk.AutoCAD.GraphicsInterface;
using ParkingOptimizer.Core.Geometry;

namespace ParkingOptimizer.Plugin;

/// <summary>
/// Opening placement (port of pk:pick-gate): a circle of diameter 6.20
/// follows the cursor and snaps to the boundary when the cursor is
/// close to it. OSNAP works as usual; the snapped point is then
/// projected onto the boundary (including the internal closing edge of
/// an open polyline).
/// </summary>
internal sealed class OpeningJig : DrawJig
{
    private readonly Polygon2 boundary;
    private readonly double radius;
    private readonly double snapDistance;
    private readonly short colorIndex;
    private readonly string message;

    public OpeningJig(Polygon2 boundary, double radius, double snapDistance, short colorIndex, string message, Point3d start)
    {
        this.boundary = boundary;
        this.radius = radius;
        this.snapDistance = snapDistance;
        this.colorIndex = colorIndex;
        this.message = message;
        Center = start;
    }

    public Point3d Center { get; private set; }

    public bool OnBoundary { get; private set; }

    public int Edge { get; private set; }

    protected override SamplerStatus Sampler(JigPrompts prompts)
    {
        JigPromptPointOptions options = new JigPromptPointOptions(message)
        {
            UserInputControls = UserInputControls.Accept3dCoordinates
        };

        PromptPointResult result = prompts.AcquirePoint(options);

        if (result.Status != PromptStatus.OK)
        {
            return SamplerStatus.Cancel;
        }

        (Vec2 point, int edge, double distance) = boundary.ClosestPoint(new Vec2(result.Value.X, result.Value.Y));
        bool onBoundary = distance <= snapDistance;
        Point3d center = onBoundary ? new Point3d(point.X, point.Y, 0.0) : new Point3d(result.Value.X, result.Value.Y, 0.0);

        if (center.IsEqualTo(Center) && onBoundary == OnBoundary)
        {
            return SamplerStatus.NoChange;
        }

        Center = center;
        OnBoundary = onBoundary;
        Edge = edge;
        return SamplerStatus.OK;
    }

    protected override bool WorldDraw(WorldDraw draw)
    {
        draw.SubEntityTraits.Color = colorIndex;
        draw.Geometry.Circle(Center, radius, Vector3d.ZAxis);
        return true;
    }
}
