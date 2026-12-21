using Autodesk.AutoCAD.DatabaseServices;
using Autodesk.AutoCAD.Geometry;
using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;

namespace ParkingOptimizer.Plugin;

/// <summary>
/// Draws all aisle rectangles as one outline: REGION union, the
/// resulting line loops are rebuilt as closed polylines and every
/// re-entrant corner gets an R3.0 arc (minimum inner radius, Sec. 13.3).
/// Falls back to the raw union curves, and then to the rectangles.
/// </summary>
internal static class AisleOutlineDrawer
{
    public static void Draw(Transaction transaction, BlockTableRecord space, IReadOnlyList<LayoutRect> aisles, string layer)
    {
        if (aisles.Count == 0)
        {
            return;
        }

        List<Polygon2> shapes = aisles.Select(a => new Polygon2(a.Corners)).ToList();
        DBObjectCollection curves = new DBObjectCollection();

        foreach (LayoutRect rect in aisles)
        {
            curves.Add(MakePolyline(rect.Corners.Select(p => new BulgeVertex2(p, 0.0)).ToList()));
        }

        List<Entity> parts = new List<Entity>();

        try
        {
            DBObjectCollection regions = Region.CreateFromCurves(curves);
            Region? union = null;

            foreach (DBObject obj in regions)
            {
                if (obj is not Region region)
                {
                    obj.Dispose();
                    continue;
                }

                if (union is null)
                {
                    union = region;
                }
                else
                {
                    union.BooleanOperation(BooleanOperationType.BoolUnite, region);
                    region.Dispose();
                }
            }

            if (union is not null)
            {
                Explode(union, parts, 0);
                union.Dispose();
            }
        }
        catch (Autodesk.AutoCAD.Runtime.Exception)
        {
            foreach (Entity e in parts)
            {
                e.Dispose();
            }

            parts.Clear();
        }

        List<Entity> output = new List<Entity>();

        if (parts.Count > 0 && parts.All(p => p is Line))
        {
            List<(Vec2, Vec2)> segments = parts
                .Cast<Line>()
                .Select(l => (new Vec2(l.StartPoint.X, l.StartPoint.Y), new Vec2(l.EndPoint.X, l.EndPoint.Y)))
                .ToList();

            foreach (List<Vec2> loop in Outline.ChainLoops(segments))
            {
                List<BulgeVertex2> filleted = Outline.FilletLoop(
                    loop,
                    p => shapes.Any(s => s.Contains(p)),
                    ParkingOptimizer.Core.Standards.ParkingParameters.MinimumInnerRadius);
                output.Add(MakePolyline(filleted));
            }

            foreach (Entity e in parts)
            {
                e.Dispose();
            }
        }
        else
        {
            output.AddRange(parts);
        }

        if (output.Count == 0)
        {
            foreach (LayoutRect rect in aisles)
            {
                output.Add(MakePolyline(rect.Corners.Select(p => new BulgeVertex2(p, 0.0)).ToList()));
            }
        }

        foreach (Entity e in output)
        {
            e.Layer = layer;
            space.AppendEntity(e);
            transaction.AddNewlyCreatedDBObject(e, true);
        }

        foreach (DBObject curve in curves)
        {
            curve.Dispose();
        }
    }

    private static void Explode(Region region, List<Entity> output, int depth)
    {
        DBObjectCollection pieces = new DBObjectCollection();
        region.Explode(pieces);

        foreach (DBObject piece in pieces)
        {
            if (piece is Region sub && depth < 4)
            {
                Explode(sub, output, depth + 1);
                sub.Dispose();
            }
            else if (piece is Entity entity)
            {
                output.Add(entity);
            }
            else
            {
                piece.Dispose();
            }
        }
    }

    private static Polyline MakePolyline(IReadOnlyList<BulgeVertex2> vertices)
    {
        Polyline polyline = new Polyline(vertices.Count);

        for (int i = 0; i < vertices.Count; i++)
        {
            polyline.AddVertexAt(i, new Point2d(vertices[i].Point.X, vertices[i].Point.Y), vertices[i].Bulge, 0.0, 0.0);
        }

        polyline.Closed = true;
        return polyline;
    }
}
