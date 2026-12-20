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
/// PK_OPT - stage 2a: perpendicular stall rows inside the boundary.
/// Obstacles, openings, cross aisles and connectivity follow in the
/// next stages.
///
/// The boundary may be an open or a closed LWPOLYLINE. An open
/// polyline is closed internally between its first and last vertex;
/// the drawing is not modified.
/// </summary>
public sealed class ParkingCommands
{
    private const string StallLayer = "PK_STALL";
    private const string AisleLayer = "PK_AISLE";

    [CommandMethod("PK_OPT")]
    public void OptimizeParking()
    {
        Document? document = Application.DocumentManager.MdiActiveDocument;

        if (document is null)
        {
            return;
        }

        Editor editor = document.Editor;

        Polygon2? boundary = SelectBoundary(document);

        if (boundary is null)
        {
            return;
        }

        ServiceLevel? level = PromptServiceLevel(editor);

        if (level is null)
        {
            return;
        }

        double? stallWidth = PromptStallWidth(editor, level.Value);

        if (stallWidth is null)
        {
            return;
        }

        TrafficMode? traffic = PromptTrafficMode(editor);

        if (traffic is null)
        {
            return;
        }

        IReadOnlyList<double>? angles = PromptRowDirection(editor, boundary);

        if (angles is null)
        {
            return;
        }

        ParkingParameters parameters = ParkingParameters.Create(level.Value, stallWidth.Value, traffic.Value);
        BoundingBox bounds = boundary.Bounds;

        editor.WriteMessage("\n===== Parking Boundary =====");
        editor.WriteMessage($"\nVertices: {boundary.Vertices.Count}");
        editor.WriteMessage($"\nArea: {boundary.Area:0.00} m2");
        editor.WriteMessage($"\nBounding box: {bounds.Width:0.00} x {bounds.Height:0.00} m");
        editor.WriteMessage("\n===== Applied Parking Parameters =====");
        editor.WriteMessage($"\nService level: {parameters.Level}");
        editor.WriteMessage($"\nTraffic: {parameters.Traffic}");
        editor.WriteMessage($"\nStall width W: {parameters.StallWidth:0.00} m");
        editor.WriteMessage($"\nStall depth: {ParkingParameters.StallDepth:0.00} m");
        editor.WriteMessage($"\nAisle width S: {parameters.AisleWidth:0.00} m");
        editor.WriteMessage($"\nWall offset e: {parameters.WallOffset:0.000} m");
        editor.WriteMessage($"\nColumn clearance d: {parameters.ColumnClearance:0.00} m");
        editor.WriteMessage($"\nParallel stall: {ParkingParameters.ParallelStallLength:0.00} x {parameters.ParallelStallWidth:0.00} m, aisle {parameters.ParallelAisleWidth:0.00} m");
        editor.WriteMessage($"\nMain axis width: {parameters.MainAxisWidth:0.00} m (+{ParkingParameters.MainAxisWallClearance:0.00} per side along a wall)");
        editor.WriteMessage($"\nMinimum inner radius: {ParkingParameters.MinimumInnerRadius:0.00} m");
        editor.WriteMessage("\n===== End Applied Parking Parameters =====");

        editor.WriteMessage("\n===== Row Layout (stage 2a) =====");
        System.Diagnostics.Stopwatch watch = System.Diagnostics.Stopwatch.StartNew();
        RowLayoutResult? best = null;

        foreach (double angle in angles)
        {
            RowLayoutResult result = RowLayoutEngine.Run(boundary, parameters, angle);
            editor.WriteMessage($"\nAngle {angle * 180.0 / Math.PI:0.00} deg -> {result.StallCount} stalls");

            if (best is null || result.StallCount > best.StallCount)
            {
                best = result;
            }
        }

        watch.Stop();

        if (best is null || best.StallCount == 0)
        {
            editor.WriteMessage("\nNo stall row fits inside the boundary.");
            editor.WriteMessage("\n===== End Row Layout =====\n");
            return;
        }

        Draw(document, best);

        editor.WriteMessage($"\nBest angle: {best.Angle * 180.0 / Math.PI:0.00} deg");
        editor.WriteMessage($"\nStalls: {best.StallCount}");
        editor.WriteMessage($"\nAisles: {best.Aisles.Count}");
        editor.WriteMessage($"\nTime: {watch.Elapsed.TotalSeconds:0.00} s");
        editor.WriteMessage($"\nLayers: {StallLayer}, {AisleLayer}");
        editor.WriteMessage("\nNote: aisles are not yet connected to each other or to openings (stage 3).");
        editor.WriteMessage("\n===== End Row Layout =====\n");
    }

    private static void Draw(Document document, RowLayoutResult layout)
    {
        Database database = document.Database;

        using DocumentLock documentLock = document.LockDocument();
        using Transaction transaction = database.TransactionManager.StartTransaction();

        EnsureLayer(transaction, database, StallLayer, 3);
        EnsureLayer(transaction, database, AisleLayer, 9);

        BlockTableRecord space = (BlockTableRecord)transaction.GetObject(database.CurrentSpaceId, OpenMode.ForWrite);

        foreach (LayoutRect rect in layout.Aisles)
        {
            AddRectangle(transaction, space, rect, AisleLayer);
        }

        foreach (LayoutRect rect in layout.Stalls)
        {
            AddRectangle(transaction, space, rect, StallLayer);
        }

        transaction.Commit();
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

    private static void AddRectangle(Transaction transaction, BlockTableRecord space, LayoutRect rect, string layer)
    {
        Polyline polyline = new Polyline(4);
        int index = 0;

        foreach (Vec2 corner in rect.Corners)
        {
            polyline.AddVertexAt(index++, new Point2d(corner.X, corner.Y), 0.0, 0.0, 0.0);
        }

        polyline.Closed = true;
        polyline.Layer = layer;

        space.AppendEntity(polyline);
        transaction.AddNewlyCreatedDBObject(polyline, true);
    }

    private static Polygon2? SelectBoundary(Document document)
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
                return new Polygon2(vertices);
            }
            catch (ArgumentException exception)
            {
                editor.WriteMessage($"\n{exception.Message}");
            }
        }
    }

    /// <summary>
    /// Checks for arc segments. On an open polyline the bulge of the
    /// last vertex has no segment and is ignored.
    /// </summary>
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

    private static double? PromptStallWidth(Editor editor, ServiceLevel level)
    {
        double minimum = AisleWidthTable.MinimumStallWidth(level);
        double maximum = AisleWidthTable.MaximumStallWidth(level);

        PromptDoubleOptions options = new PromptDoubleOptions($"\nStall width ({minimum:0.00}-{maximum:0.00})")
        {
            AllowNegative = false,
            AllowZero = false,
            AllowNone = true,
            DefaultValue = 2.50,
            UseDefaultValue = true
        };

        while (true)
        {
            PromptDoubleResult result = editor.GetDouble(options);

            if (result.Status != PromptStatus.OK)
            {
                return null;
            }

            if (result.Value >= minimum - 1e-6 && result.Value <= maximum + 1e-6)
            {
                return result.Value;
            }

            editor.WriteMessage("\nOut of range.");
        }
    }

    private static TrafficMode? PromptTrafficMode(Editor editor)
    {
        PromptKeywordOptions options = new PromptKeywordOptions("\nTraffic [OneWay/TwoWay]", "OneWay TwoWay")
        {
            AllowNone = true
        };
        options.Keywords.Default = "TwoWay";

        PromptResult result = editor.GetKeywords(options);

        if (result.Status != PromptStatus.OK)
        {
            return null;
        }

        return result.StringResult == "OneWay" ? TrafficMode.OneWay : TrafficMode.TwoWay;
    }

    /// <summary>
    /// Auto: dominant edge directions and their perpendiculars.
    /// Manual: two picked points (WCS), independent of ANGBASE/ANGDIR.
    /// </summary>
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
