using Autodesk.AutoCAD.ApplicationServices;
using Autodesk.AutoCAD.DatabaseServices;
using Autodesk.AutoCAD.EditorInput;
using Autodesk.AutoCAD.Geometry;
using Autodesk.AutoCAD.Runtime;
using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Plugin;

/// <summary>
/// Stage 1 command: selects the boundary, reads the service level and
/// stall width, and reports the applied design parameters. The layout
/// engine is ported from PKMAX.lsp in the following stages.
///
/// The boundary may be an open or a closed LWPOLYLINE. An open
/// polyline is closed internally between its first and last vertex;
/// the drawing is not modified.
/// </summary>
public sealed class ParkingCommands
{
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
        editor.WriteMessage("\nStage 1: parameters only. Stall layout is added in stage 2.\n");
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
}