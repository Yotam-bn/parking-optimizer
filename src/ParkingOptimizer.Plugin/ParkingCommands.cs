using Autodesk.AutoCAD.ApplicationServices;
using Autodesk.AutoCAD.DatabaseServices;
using Autodesk.AutoCAD.EditorInput;
using Autodesk.AutoCAD.Geometry;
using Autodesk.AutoCAD.Runtime;
using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Layout;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Plugin;

/// <summary>
/// PK_OPT - port of PKMAX v1.5 stages A-C:
/// boundary, obstacle layers (cores / MAMAD / columns), openings placed
/// with a circle that snaps to the boundary (two-way / entrance only /
/// exit only), service level and row direction. Traffic is derived
/// from the openings. Stall and aisle widths are optimized; cross
/// aisles and access aisles build one connected network.
///
/// Not yet ported from PKMAX: MAMAD wall trimming, S-maneuver aisles,
/// side fill / row shift / dead-end removal, R3.0 fillets on the
/// aisle outline and width dimensions.
/// </summary>
public sealed class ParkingCommands
{
    private const string StallLayer = "PK_STALL";
    private const string ParallelLayer = "PK_PARALLEL";
    private const string TaperLayer = "PK_TAPER";
    private const string AisleLayer = "PK_AISLE";
    private const string InfoLayer = "PK_INFO";

    [CommandMethod("PK_OPT")]
    public void OptimizeParking()
    {
        Document? document = Application.DocumentManager.MdiActiveDocument;

        if (document is null)
        {
            return;
        }

        Editor editor = document.Editor;
        Database database = document.Database;

        (Polygon2 Polygon, ObjectId Id)? selected = SelectBoundary(document);

        if (selected is null)
        {
            return;
        }

        Polygon2 boundary = selected.Value.Polygon;
        BoundingBox bounds = boundary.Bounds;

        List<Obstacle> obstacles = new List<Obstacle>();

        foreach ((string prompt, ObstacleKind kind) in new[]
                 {
                     ("\nSelect an object on the CORES layer <none>: ", ObstacleKind.Core),
                     ("\nSelect an object on the MAMAD layer <none>: ", ObstacleKind.Mamad),
                     ("\nSelect an object on the COLUMNS layer <none>: ", ObstacleKind.Column)
                 })
        {
            (bool ok, string? layer) = PickLayer(document, prompt);

            if (!ok)
            {
                return;
            }

            if (layer is not null)
            {
                List<Obstacle> found = ObstacleCollector.Collect(editor, database, layer, kind, bounds);
                editor.WriteMessage($"\n  {kind}: {found.Count} outlines on layer {layer}");
                obstacles.AddRange(found);
            }
        }

        List<Opening>? openings = PromptOpenings(document, boundary);

        if (openings is null)
        {
            return;
        }

        ServiceLevel? level = PromptServiceLevel(editor);

        if (level is null)
        {
            return;
        }

        IReadOnlyList<double>? angles = PromptRowDirection(editor, boundary);

        if (angles is null)
        {
            return;
        }

        object insUnits = Application.GetSystemVariable("INSUNITS");

        if (insUnits is short units && units != 0 && units != 6)
        {
            editor.WriteMessage("\n*** Warning: INSUNITS is not meters. PK_OPT assumes 1 unit = 1 m ***");
        }

        editor.WriteMessage("\n===== PK_OPT =====");
        editor.WriteMessage($"\nBoundary: {boundary.Vertices.Count} vertices, area {boundary.Area:0.00} m2");
        editor.WriteMessage($"\nObstacles: {obstacles.Count}   Openings: {openings.Count}   Directions: {angles.Count}");

        System.Diagnostics.Stopwatch watch = System.Diagnostics.Stopwatch.StartNew();
        ParkingLayoutResult result;

        try
        {
            result = CombinedLayoutEngine.Run(
                new ParkingInput(boundary, obstacles, openings, level.Value, angles),
                line => editor.WriteMessage("\n" + line));
        }
        catch (System.Exception exception)
        {
            editor.WriteMessage($"\nPK_OPT error: {exception.Message}");
            return;
        }

        watch.Stop();
        Draw(document, result, level.Value, bounds);

        editor.WriteMessage("\n===== Result =====");
        editor.WriteMessage($"\nTraffic: {result.Traffic}");
        editor.WriteMessage($"\nAngle: {ParkingLayoutEngine.Degrees(result.Angle):0.00} deg");
        editor.WriteMessage($"\nConnected stalls: {result.StallCount} (perpendicular {result.Stalls.Count}, parallel {result.ParallelStalls.Count})");
        editor.WriteMessage($"\nCross aisles: {result.CrossAisles}");
        editor.WriteMessage($"\nOpenings connected: {result.ConnectedOpenings}/{result.Openings.Count}");

        foreach (IGrouping<double, LayoutRect> group in result.Stalls
                     .GroupBy(s => Math.Round(Vec2.Distance(s.A, s.B), 2))
                     .OrderBy(g => g.Key))
        {
            editor.WriteMessage($"\n  W={group.Key:0.00}: {group.Count()} stalls");
        }

        if (result.UnconnectedStalls > 0)
        {
            editor.WriteMessage($"\n  {result.UnconnectedStalls} stalls were outside the network and were dropped");
        }

        if (result.ConnectedOpenings < result.Openings.Count)
        {
            editor.WriteMessage($"\n*** WARNING: {result.Openings.Count - result.ConnectedOpenings} opening(s) NOT connected to the aisle network ***");
        }

        editor.WriteMessage($"\nTime: {watch.Elapsed.TotalSeconds:0.00} s");
        editor.WriteMessage("\n===== End PK_OPT =====\n");
    }

    // ------------------------------------------------------------------ drawing

    private static void Draw(Document document, ParkingLayoutResult result, ServiceLevel level, BoundingBox bounds)
    {
        Database database = document.Database;

        using DocumentLock documentLock = document.LockDocument();
        using Transaction transaction = database.TransactionManager.StartTransaction();

        EnsureLayer(transaction, database, StallLayer, 3);
        EnsureLayer(transaction, database, ParallelLayer, 4);
        EnsureLayer(transaction, database, TaperLayer, 8);
        EnsureLayer(transaction, database, AisleLayer, 9);
        EnsureLayer(transaction, database, InfoLayer, 2);

        BlockTableRecord space = (BlockTableRecord)transaction.GetObject(database.CurrentSpaceId, OpenMode.ForWrite);

        AisleOutlineDrawer.Draw(transaction, space, result.Aisles, AisleLayer);

        foreach (LayoutRect rect in result.Stalls)
        {
            AddPolygon(transaction, space, rect.Corners, StallLayer);
        }

        foreach (LayoutRect rect in result.ParallelStalls)
        {
            AddPolygon(transaction, space, rect.Corners, ParallelLayer);
        }

        foreach (IReadOnlyList<Vec2> taper in result.Tapers)
        {
            AddPolygon(transaction, space, taper, TaperLayer);
        }

        string levelText = level switch
        {
            ServiceLevel.Level1 => "L1",
            ServiceLevel.Level2 => "L2",
            _ => "L3"
        };

        DBText text = new DBText
        {
            Position = new Point3d(bounds.MinX, bounds.MaxY + 2.0, 0.0),
            Height = 1.5,
            Layer = InfoLayer,
            TextString = $"PK_OPT: {result.StallCount} stalls (perp {result.Stalls.Count}, parallel {result.ParallelStalls.Count})  {levelText}  "
                + $"{(result.Traffic == TrafficMode.TwoWay ? "two-way" : "one-way")}  openings {result.ConnectedOpenings}/{result.Openings.Count}"
        };
        space.AppendEntity(text);
        transaction.AddNewlyCreatedDBObject(text, true);

        transaction.Commit();
    }

    /// <summary>Union of all aisle rectangles as one outline (REGION union); rectangles if the union fails.</summary>
    private static void DrawAisleOutline(Transaction transaction, BlockTableRecord space, IReadOnlyList<LayoutRect> aisles)
    {
        if (aisles.Count == 0)
        {
            return;
        }

        DBObjectCollection curves = new DBObjectCollection();

        foreach (LayoutRect rect in aisles)
        {
            curves.Add(MakePolyline(rect.Corners));
        }

        List<Entity> output = new List<Entity>();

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
                ExplodeRegion(union, output, 0);
                union.Dispose();
            }
        }
        catch (Autodesk.AutoCAD.Runtime.Exception)
        {
            foreach (Entity e in output)
            {
                e.Dispose();
            }

            output.Clear();
        }

        if (output.Count == 0)
        {
            foreach (LayoutRect rect in aisles)
            {
                AddPolygon(transaction, space, rect.Corners, AisleLayer);
            }
        }
        else
        {
            foreach (Entity e in output)
            {
                e.Layer = AisleLayer;
                space.AppendEntity(e);
                transaction.AddNewlyCreatedDBObject(e, true);
            }
        }

        foreach (DBObject curve in curves)
        {
            curve.Dispose();
        }
    }

    private static void ExplodeRegion(Region region, List<Entity> output, int depth)
    {
        DBObjectCollection parts = new DBObjectCollection();
        region.Explode(parts);

        foreach (DBObject part in parts)
        {
            if (part is Region sub && depth < 4)
            {
                ExplodeRegion(sub, output, depth + 1);
                sub.Dispose();
            }
            else if (part is Entity entity)
            {
                output.Add(entity);
            }
            else
            {
                part.Dispose();
            }
        }
    }

    private static Polyline MakePolyline(IReadOnlyList<Vec2> points)
    {
        Polyline polyline = new Polyline(points.Count);

        for (int i = 0; i < points.Count; i++)
        {
            polyline.AddVertexAt(i, new Point2d(points[i].X, points[i].Y), 0.0, 0.0, 0.0);
        }

        polyline.Closed = true;
        return polyline;
    }

    private static void AddPolygon(Transaction transaction, BlockTableRecord space, IReadOnlyList<Vec2> points, string layer)
    {
        Polyline polyline = MakePolyline(points);
        polyline.Layer = layer;
        space.AppendEntity(polyline);
        transaction.AddNewlyCreatedDBObject(polyline, true);
    }

    private static void EnsureLayer(Transaction transaction, Database database, string name, short colorIndex)
    {
        LayerTable layers = (LayerTable)transaction.GetObject(database.LayerTableId, OpenMode.ForRead);

        if (layers.Has(name))
        {
            return;
        }

        layers.UpgradeOpen();

        LayerTableRecord layer = new LayerTableRecord
        {
            Name = name,
            Color = Autodesk.AutoCAD.Colors.Color.FromColorIndex(Autodesk.AutoCAD.Colors.ColorMethod.ByAci, colorIndex)
        };

        layers.Add(layer);
        transaction.AddNewlyCreatedDBObject(layer, true);
    }

    // ------------------------------------------------------------------ openings

    private static List<Opening>? PromptOpenings(Document document, Polygon2 boundary)
    {
        Editor editor = document.Editor;

        PromptIntegerOptions countOptions = new PromptIntegerOptions("\nNumber of openings")
        {
            AllowNone = true,
            AllowZero = false,
            AllowNegative = false,
            DefaultValue = 1,
            UseDefaultValue = true
        };

        PromptIntegerResult countResult = editor.GetInteger(countOptions);

        if (countResult.Status != PromptStatus.OK)
        {
            return null;
        }

        int total = countResult.Value;
        int twoWay;
        int entrances;

        if (total == 1)
        {
            twoWay = 1;
            entrances = 0;
        }
        else
        {
            int? value = AskCount(editor, $"\nHow many two-way openings (0-{total})", 0, total, 0);

            if (value is null)
            {
                return null;
            }

            twoWay = value.Value;

            if (twoWay == total)
            {
                entrances = 0;
            }
            else
            {
                while (true)
                {
                    int? e = AskCount(editor, $"\nHow many entrances only (0-{total - twoWay})", 0, total - twoWay, null);

                    if (e is null)
                    {
                        return null;
                    }

                    if (twoWay == 0 && (e.Value == 0 || e.Value == total))
                    {
                        editor.WriteMessage("\nWithout a two-way opening at least one entrance and one exit are required.");
                        continue;
                    }

                    entrances = e.Value;
                    break;
                }
            }
        }

        int exits = total - twoWay - entrances;
        editor.WriteMessage($"\n  two-way {twoWay}, entrances {entrances}, exits {exits}");
        editor.WriteMessage(twoWay > 0
            ? "\nTraffic: TWO-WAY (aisles >= 5.80, connected network)"
            : "\nTraffic: ONE-WAY (main axis >= 3.50, network must form loops - no dead ends)");

        List<Opening> openings = new List<Opening>();

        foreach ((OpeningKind kind, int count) in new[] { (OpeningKind.TwoWay, twoWay), (OpeningKind.Entrance, entrances), (OpeningKind.Exit, exits) })
        {
            for (int i = 1; i <= count; i++)
            {
                Opening? opening = PickOpening(document, boundary, kind, i);

                if (opening is null)
                {
                    return null;
                }

                openings.Add(opening);
            }
        }

        return openings;
    }

    private static int? AskCount(Editor editor, string message, int minimum, int maximum, int? defaultValue)
    {
        PromptIntegerOptions options = new PromptIntegerOptions(message)
        {
            AllowNone = defaultValue is not null,
            AllowNegative = false,
            AllowZero = true,
            LowerLimit = minimum,
            UpperLimit = maximum
        };

        if (defaultValue is not null)
        {
            options.DefaultValue = defaultValue.Value;
            options.UseDefaultValue = true;
        }

        PromptIntegerResult result = editor.GetInteger(options);
        return result.Status == PromptStatus.OK ? result.Value : null;
    }

    private static Opening? PickOpening(Document document, Polygon2 boundary, OpeningKind kind, int index)
    {
        Editor editor = document.Editor;
        (string layer, short color, string text) = kind switch
        {
            OpeningKind.Entrance => ("PK_ENTRY", (short)3, "entrance"),
            OpeningKind.Exit => ("PK_EXIT", (short)1, "exit"),
            _ => ("PK_ACCESS", (short)2, "two-way opening")
        };

        double radius = ParkingParameters.OpeningDiameter / 2.0;
        double viewSize = Convert.ToDouble(Application.GetSystemVariable("VIEWSIZE"));
        double snapDistance = Math.Max(2.0 * ParkingParameters.OpeningDiameter, viewSize / 12.0);
        Vec2 first = boundary.Vertices[0];
        Point3d start = new Point3d(first.X, first.Y, 0.0);

        while (true)
        {
            OpeningJig jig = new OpeningJig(boundary, radius, snapDistance, color, $"\nPlace {text} {index} on the boundary (OSNAP active): ", start);
            PromptResult result = editor.Drag(jig);

            if (result.Status != PromptStatus.OK)
            {
                return null;
            }

            if (!jig.OnBoundary)
            {
                editor.WriteMessage("\nNot on the boundary polygon - try again.");
                start = jig.Center;
                continue;
            }

            Vec2 center = new Vec2(jig.Center.X, jig.Center.Y);
            (Vec2 point, int edge, _) = boundary.ClosestPoint(center);
            Vec2 normal = boundary.InwardNormal(edge, point);

            using (DocumentLock documentLock = document.LockDocument())
            using (Transaction transaction = document.Database.TransactionManager.StartTransaction())
            {
                EnsureLayer(transaction, document.Database, layer, color);
                BlockTableRecord space = (BlockTableRecord)transaction.GetObject(document.Database.CurrentSpaceId, OpenMode.ForWrite);
                Circle circle = new Circle(new Point3d(point.X, point.Y, 0.0), Vector3d.ZAxis, radius) { Layer = layer };
                space.AppendEntity(circle);
                transaction.AddNewlyCreatedDBObject(circle, true);
                transaction.Commit();
            }

            return new Opening(kind, point, normal);
        }
    }

    // ------------------------------------------------------------------ prompts

    private static (bool Ok, string? Layer) PickLayer(Document document, string message)
    {
        Editor editor = document.Editor;
        PromptEntityOptions options = new PromptEntityOptions(message)
        {
            AllowNone = true
        };

        PromptEntityResult result = editor.GetEntity(options);

        if (result.Status == PromptStatus.None)
        {
            return (true, null);
        }

        if (result.Status != PromptStatus.OK)
        {
            return (false, null);
        }

        using Transaction transaction = document.Database.TransactionManager.StartTransaction();
        Entity entity = (Entity)transaction.GetObject(result.ObjectId, OpenMode.ForRead);
        string layer = entity.Layer;
        transaction.Commit();
        editor.WriteMessage($"  -> layer: {layer}");
        return (true, layer);
    }

    private static (Polygon2 Polygon, ObjectId Id)? SelectBoundary(Document document)
    {
        Editor editor = document.Editor;
        PromptEntityOptions options = new PromptEntityOptions("\nSelect the parking boundary polyline (open or closed): ");
        options.SetRejectMessage("\nOnly an LWPOLYLINE is accepted.");
        options.AddAllowedClass(typeof(Polyline), true);

        while (true)
        {
            PromptEntityResult result = editor.GetEntity(options);

            if (result.Status != PromptStatus.OK)
            {
                return null;
            }

            List<Vec2> vertices;
            bool closed;

            using (Transaction transaction = document.Database.TransactionManager.StartTransaction())
            {
                Polyline polyline = (Polyline)transaction.GetObject(result.ObjectId, OpenMode.ForRead);

                if (HasArcSegments(polyline))
                {
                    transaction.Commit();
                    editor.WriteMessage("\nArc segments are not supported yet. Select a boundary with straight segments.");
                    continue;
                }

                closed = polyline.Closed;
                vertices = new List<Vec2>(polyline.NumberOfVertices);

                for (int i = 0; i < polyline.NumberOfVertices; i++)
                {
                    Point2d point = polyline.GetPoint2dAt(i);
                    vertices.Add(new Vec2(point.X, point.Y));
                }

                transaction.Commit();
            }

            if (!closed && vertices.Count >= 2)
            {
                double gap = Vec2.Distance(vertices[0], vertices[^1]);
                editor.WriteMessage(gap > 1e-6
                    ? $"\nOpen polyline: closed internally between its endpoints (gap {gap:0.00} m). The drawing is not changed."
                    : "\nOpen polyline with coincident endpoints: treated as closed.");
            }

            try
            {
                return (new Polygon2(vertices), result.ObjectId);
            }
            catch (ArgumentException exception)
            {
                editor.WriteMessage($"\n{exception.Message}");
            }
        }
    }

    private static bool HasArcSegments(Polyline polyline)
    {
        int segmentCount = polyline.Closed ? polyline.NumberOfVertices : polyline.NumberOfVertices - 1;

        for (int i = 0; i < segmentCount; i++)
        {
            if (Math.Abs(polyline.GetBulgeAt(i)) > 1e-9)
            {
                return true;
            }
        }

        return false;
    }

    private static ServiceLevel? PromptServiceLevel(Editor editor)
    {
        PromptKeywordOptions options = new PromptKeywordOptions("\nService level [Level1/Level2/Level3]", "Level1 Level2 Level3")
        {
            AllowNone = true
        };
        options.Keywords.Default = "Level2";

        PromptResult result = editor.GetKeywords(options);

        if (result.Status != PromptStatus.OK)
        {
            return null;
        }

        return result.StringResult switch
        {
            "Level1" => ServiceLevel.Level1,
            "Level3" => ServiceLevel.Level3,
            _ => ServiceLevel.Level2
        };
    }

    private static IReadOnlyList<double>? PromptRowDirection(Editor editor, Polygon2 boundary)
    {
        PromptKeywordOptions options = new PromptKeywordOptions("\nRow direction [Auto/Manual]", "Auto Manual")
        {
            AllowNone = true
        };
        options.Keywords.Default = "Auto";

        PromptResult result = editor.GetKeywords(options);

        if (result.Status != PromptStatus.OK)
        {
            return null;
        }

        if (result.StringResult != "Manual")
        {
            return RowLayoutEngine.CandidateAngles(boundary);
        }

        PromptPointResult first = editor.GetPoint("\nRow direction - first point: ");

        if (first.Status != PromptStatus.OK)
        {
            return null;
        }

        PromptPointOptions secondOptions = new PromptPointOptions("\nRow direction - second point: ")
        {
            UseBasePoint = true,
            BasePoint = first.Value
        };
        PromptPointResult second = editor.GetPoint(secondOptions);

        if (second.Status != PromptStatus.OK)
        {
            return null;
        }

        Matrix3d ucs = editor.CurrentUserCoordinateSystem;
        Point3d a = first.Value.TransformBy(ucs);
        Point3d b = second.Value.TransformBy(ucs);

        if (a.DistanceTo(b) < 1e-6)
        {
            editor.WriteMessage("\nThe two points coincide - using Auto.");
            return RowLayoutEngine.CandidateAngles(boundary);
        }

        return [Math.Atan2(b.Y - a.Y, b.X - a.X)];
    }
}
