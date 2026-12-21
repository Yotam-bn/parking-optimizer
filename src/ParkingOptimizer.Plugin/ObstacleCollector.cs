using Autodesk.AutoCAD.DatabaseServices;
using Autodesk.AutoCAD.EditorInput;
using Autodesk.AutoCAD.Geometry;
using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;

namespace ParkingOptimizer.Plugin;

/// <summary>
/// Collects obstacle outlines from a layer (port of pk:collect / pk:ent-polys):
/// polylines and curves are sampled, circles become 16-gons, blocks
/// become the minimum-area rectangle of their exploded geometry,
/// hatches use their loops; anything else uses its extents.
/// Only outlines whose extents overlap the boundary extents are kept.
/// </summary>
internal static class ObstacleCollector
{
    public static List<Obstacle> Collect(Editor editor, Database database, string layer, ObstacleKind kind, BoundingBox boundaryBox)
    {
        List<Obstacle> result = new List<Obstacle>();
        SelectionFilter filter = new SelectionFilter(new[] { new TypedValue((int)DxfCode.LayerName, layer) });
        PromptSelectionResult selection = editor.SelectAll(filter);

        if (selection.Status != PromptStatus.OK)
        {
            return result;
        }

        using Transaction transaction = database.TransactionManager.StartTransaction();
        ObjectId space = database.CurrentSpaceId;

        foreach (ObjectId id in selection.Value.GetObjectIds())
        {
            if (transaction.GetObject(id, OpenMode.ForRead) is not Entity entity || entity.OwnerId != space)
            {
                continue;
            }

            List<List<Vec2>> outlines;

            try
            {
                outlines = Outlines(entity);
            }
            catch (Autodesk.AutoCAD.Runtime.Exception)
            {
                continue;
            }

            foreach (List<Vec2> outline in outlines)
            {
                List<Vec2> clean = Clean(outline);

                if (clean.Count < 3)
                {
                    continue;
                }

                Obstacle obstacle = new Obstacle(kind, clean);

                if (obstacle.Box.Overlaps(boundaryBox))
                {
                    result.Add(obstacle);
                }
            }
        }

        transaction.Commit();
        return result;
    }

    private static List<List<Vec2>> Outlines(Entity entity)
    {
        switch (entity)
        {
            case Circle circle:
            {
                double r = circle.Radius / Math.Cos(Math.PI / 16.0);
                List<Vec2> points = new List<Vec2>();

                for (int i = 0; i < 16; i++)
                {
                    double a = i * Math.PI / 8.0;
                    points.Add(new Vec2(circle.Center.X + r * Math.Cos(a), circle.Center.Y + r * Math.Sin(a)));
                }

                return new List<List<Vec2>> { points };
            }

            case Curve curve:
                return new List<List<Vec2>> { SampleCurve(curve) };

            case BlockReference block:
            {
                List<Vec2> points = new List<Vec2>();
                CollectBlockPoints(block, points, 0);
                IReadOnlyList<Vec2>? rectangle = points.Count > 2 ? ConvexHull.MinimumAreaRectangle(points) : null;
                return new List<List<Vec2>> { rectangle is not null ? rectangle.ToList() : Extents(entity) };
            }

            case Hatch hatch:
            {
                List<List<Vec2>> loops = HatchLoops(hatch);
                return loops.Count > 0 ? loops : new List<List<Vec2>> { Extents(entity) };
            }

            default:
                return new List<List<Vec2>> { Extents(entity) };
        }
    }

    private static List<Vec2> SampleCurve(Curve curve)
    {
        List<Vec2> points = new List<Vec2>();

        if (curve is Polyline polyline)
        {
            for (int i = 0; i < polyline.NumberOfVertices; i++)
            {
                Point2d p = polyline.GetPoint2dAt(i);
                points.Add(new Vec2(p.X, p.Y));

                bool hasSegment = polyline.Closed || i < polyline.NumberOfVertices - 1;

                if (hasSegment && Math.Abs(polyline.GetBulgeAt(i)) > 1e-9)
                {
                    for (int j = 1; j < 8; j++)
                    {
                        Point3d q = polyline.GetPointAtParameter(i + j / 8.0);
                        points.Add(new Vec2(q.X, q.Y));
                    }
                }
            }

            return points;
        }

        double start = curve.StartParam;
        double end = curve.EndParam;
        const int samples = 32;

        for (int i = 0; i <= samples; i++)
        {
            Point3d p = curve.GetPointAtParameter(start + (end - start) * i / samples);
            points.Add(new Vec2(p.X, p.Y));
        }

        return points;
    }

    private static void CollectBlockPoints(BlockReference block, List<Vec2> points, int depth)
    {
        DBObjectCollection parts = new DBObjectCollection();
        block.Explode(parts);

        foreach (DBObject part in parts)
        {
            try
            {
                if (part is BlockReference nested && depth < 4)
                {
                    CollectBlockPoints(nested, points, depth + 1);
                }
                else if (part is Circle circle)
                {
                    points.AddRange(Outlines(circle)[0]);
                }
                else if (part is Curve curve)
                {
                    points.AddRange(SampleCurve(curve));
                }
            }
            catch (Autodesk.AutoCAD.Runtime.Exception)
            {
            }
            finally
            {
                part.Dispose();
            }
        }
    }

    private static List<List<Vec2>> HatchLoops(Hatch hatch)
    {
        List<List<Vec2>> loops = new List<List<Vec2>>();

        for (int i = 0; i < hatch.NumberOfLoops; i++)
        {
            HatchLoop loop = hatch.GetLoopAt(i);
            List<Vec2> points = new List<Vec2>();

            if (loop.IsPolyline)
            {
                foreach (BulgeVertex vertex in loop.Polyline)
                {
                    points.Add(new Vec2(vertex.Vertex.X, vertex.Vertex.Y));
                }
            }
            else
            {
                foreach (Curve2d segment in loop.Curves)
                {
                    foreach (Point2d p in segment.GetSamplePoints(8))
                    {
                        points.Add(new Vec2(p.X, p.Y));
                    }
                }
            }

            if (points.Count > 2)
            {
                loops.Add(points);
            }
        }

        return loops;
    }

    private static List<Vec2> Extents(Entity entity)
    {
        Extents3d e = entity.GeometricExtents;
        return new List<Vec2>
        {
            new Vec2(e.MinPoint.X, e.MinPoint.Y),
            new Vec2(e.MaxPoint.X, e.MinPoint.Y),
            new Vec2(e.MaxPoint.X, e.MaxPoint.Y),
            new Vec2(e.MinPoint.X, e.MaxPoint.Y)
        };
    }

    private static List<Vec2> Clean(List<Vec2> points)
    {
        List<Vec2> result = new List<Vec2>();

        foreach (Vec2 p in points)
        {
            if (result.Count == 0 || Vec2.Distance(result[^1], p) > 0.001)
            {
                result.Add(p);
            }
        }

        if (result.Count > 1 && Vec2.Distance(result[0], result[^1]) < 0.001)
        {
            result.RemoveAt(result.Count - 1);
        }

        return result;
    }
}
