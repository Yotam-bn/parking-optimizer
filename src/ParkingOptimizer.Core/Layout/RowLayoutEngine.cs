using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Core.Layout;

/// <summary>
/// Stage 2a row engine (port of the PKMAX bands + DP, perpendicular
/// stalls only, no obstacles, no connectivity).
///
/// In the local frame rows run along x. A perpendicular stall row is
/// 5.00 deep: a 1.20 rear strip (no wall offset, Sec. 9.2) and a 3.80
/// near strip that keeps e = (W - 1.80) / 2 from side walls (Sec. 9.1).
/// The aisle of width S lies on the near side.
///
/// Module types (bottom to top):
///   1  stalls | aisle | stalls
///   2  stalls | aisle
///   3  aisle  | stalls
/// A dynamic programme over the y-grid picks the module sequence with
/// the maximum number of stalls.
/// </summary>
public static class RowLayoutEngine
{
    public const double DefaultStep = 0.1;

    private const double CountTolerance = 1e-6;

    public static RowLayoutResult Run(Polygon2 worldBoundary, ParkingParameters parameters, double angle, double step = DefaultStep)
    {
        ArgumentNullException.ThrowIfNull(worldBoundary);
        ArgumentNullException.ThrowIfNull(parameters);

        LocalFrame frame = new LocalFrame(worldBoundary.Vertices[0], angle);
        Polygon2 local = new Polygon2(worldBoundary.Vertices.Select(frame.ToLocal));
        StripField field = new StripField(local, step);

        int n12 = field.StepsFor(ParkingParameters.RearStrip);
        int nD = field.StepsFor(ParkingParameters.StallDepth);
        int nNear = nD - n12;
        int nS = field.StepsFor(parameters.AisleWidth);
        int k = field.K;

        IReadOnlyList<Interval>[] rear = field.FreeForAll(n12);
        IReadOnlyList<Interval>[] near = field.FreeForAll(nNear);
        IReadOnlyList<Interval>[] aisle = field.FreeForAll(nS);

        Context context = new Context(field, parameters, rear, near, aisle, n12, nD, nNear, nS);

        int[] countAbove = new int[k + 1];
        int[] countBelow = new int[k + 1];

        for (int i = 0; i <= k; i++)
        {
            countAbove[i] = CountStalls(context.RowWithAisleAbove(i), parameters.StallWidth);
            countBelow[i] = CountStalls(context.RowWithAisleBelow(i), parameters.StallWidth);
        }

        (int Id, int Height)[] types =
        [
            (1, 2 * nD + nS),
            (2, nD + nS),
            (3, nS + nD)
        ];

        int[] best = new int[k + 2];
        int[] choice = new int[k + 2];

        for (int i = k; i >= 0; i--)
        {
            best[i] = best[i + 1];
            choice[i] = 0;

            foreach ((int id, int height) in types)
            {
                int rest = i + height <= k + 1 ? best[i + height] : 0;
                int value = ModuleCount(id, i, countAbove, countBelow, nD, nS, k) + rest;

                if (value > best[i])
                {
                    best[i] = value;
                    choice[i] = id;
                }
            }
        }

        List<LayoutRect> stalls = new List<LayoutRect>();
        List<LayoutRect> aisles = new List<LayoutRect>();
        int index = 0;

        while (index <= k)
        {
            int id = choice[index];

            if (id == 0)
            {
                index++;
                continue;
            }

            BuildModule(context, frame, id, index, stalls, aisles);
            index += types.First(t => t.Id == id).Height;
        }

        return new RowLayoutResult(angle, stalls.Count, stalls, aisles);
    }

    /// <summary>
    /// Row directions to test (port of pk:angle-cands): the three
    /// dominant edge directions (edges longer than 1 m, grouped within
    /// 1 degree, weighted by length) and their perpendiculars.
    /// </summary>
    public static IReadOnlyList<double> CandidateAngles(Polygon2 boundary)
    {
        ArgumentNullException.ThrowIfNull(boundary);

        const double quarter = Math.PI / 2.0;
        const double groupTolerance = Math.PI / 180.0;
        List<(double Angle, double Length)> groups = new List<(double, double)>();
        int count = boundary.Vertices.Count;

        for (int i = 0; i < count; i++)
        {
            Vec2 p = boundary.Vertices[i];
            Vec2 q = boundary.Vertices[(i + 1) % count];
            double length = Vec2.Distance(p, q);

            if (length <= 1.0)
            {
                continue;
            }

            double a = Math.Atan2(q.Y - p.Y, q.X - p.X) % quarter;

            if (a < 0.0)
            {
                a += quarter;
            }

            if (a > quarter - groupTolerance)
            {
                a = 0.0;
            }

            int hit = groups.FindIndex(g => Math.Abs(g.Angle - a) < groupTolerance);

            if (hit >= 0)
            {
                groups[hit] = (groups[hit].Angle, groups[hit].Length + length);
            }
            else
            {
                groups.Add((a, length));
            }
        }

        if (groups.Count == 0)
        {
            groups.Add((0.0, 1.0));
        }

        List<double> result = new List<double>();

        foreach (var (a, _) in groups.OrderByDescending(g => g.Length).Take(3))
        {
            result.Add(a);
            result.Add(a + quarter);
        }

        return result;
    }

    private static int ModuleCount(int id, int i, int[] above, int[] below, int nD, int nS, int k)
    {
        int At(int[] values, int index) => index >= 0 && index <= k ? values[index] : 0;

        return id switch
        {
            1 => At(above, i) + At(below, i + nD + nS),
            2 => At(above, i),
            3 => At(below, i + nS),
            _ => 0
        };
    }

    private static int CountStalls(IReadOnlyList<Interval> free, double stallWidth)
    {
        int count = 0;

        foreach (Interval interval in free)
        {
            count += (int)Math.Floor(interval.Length / stallWidth + CountTolerance);
        }

        return count;
    }

    private static void BuildModule(Context c, LocalFrame frame, int id, int i, List<LayoutRect> stalls, List<LayoutRect> aisles)
    {
        List<Interval> aisleSpans = new List<Interval>();
        int aisleIndex = id == 3 ? i : i + c.ND;

        if (id is 1 or 2)
        {
            aisleSpans.AddRange(AddRow(c, frame, c.RowWithAisleAbove(i), i, stalls));
        }

        if (id == 1)
        {
            aisleSpans.AddRange(AddRow(c, frame, c.RowWithAisleBelow(i + c.ND + c.NS), i + c.ND + c.NS, stalls));
        }

        if (id == 3)
        {
            aisleSpans.AddRange(AddRow(c, frame, c.RowWithAisleBelow(i + c.NS), i + c.NS, stalls));
        }

        double y0 = c.Field.Y(aisleIndex);
        double y1 = c.Field.Y(aisleIndex + c.NS);

        foreach (Interval span in Merge(aisleSpans))
        {
            aisles.Add(ToWorld(frame, span.Low, y0, span.High, y1));
        }
    }

    private static IEnumerable<Interval> AddRow(Context c, LocalFrame frame, IReadOnlyList<Interval> free, int rowIndex, List<LayoutRect> stalls)
    {
        double y0 = c.Field.Y(rowIndex);
        double y1 = c.Field.Y(rowIndex + c.ND);
        double w = c.Parameters.StallWidth;
        List<Interval> spans = new List<Interval>();

        foreach (Interval interval in free)
        {
            int n = (int)Math.Floor(interval.Length / w + CountTolerance);

            for (int j = 0; j < n; j++)
            {
                double x0 = interval.Low + j * w;
                stalls.Add(ToWorld(frame, x0, y0, x0 + w, y1));
            }

            if (n > 0)
            {
                spans.Add(new Interval(interval.Low, interval.Low + n * w));
            }
        }

        return spans;
    }

    private static IEnumerable<Interval> Merge(List<Interval> spans)
    {
        List<Interval> result = new List<Interval>();

        foreach (Interval span in spans.OrderBy(s => s.Low))
        {
            if (result.Count > 0 && span.Low <= result[^1].High + IntervalSet.Tolerance)
            {
                result[^1] = new Interval(result[^1].Low, Math.Max(result[^1].High, span.High));
            }
            else
            {
                result.Add(span);
            }
        }

        return result;
    }

    private static LayoutRect ToWorld(LocalFrame frame, double x0, double y0, double x1, double y1) =>
        new LayoutRect(
            frame.ToWorld(new Vec2(x0, y0)),
            frame.ToWorld(new Vec2(x1, y0)),
            frame.ToWorld(new Vec2(x1, y1)),
            frame.ToWorld(new Vec2(x0, y1)));

    private sealed record Context(
        StripField Field,
        ParkingParameters Parameters,
        IReadOnlyList<Interval>[] Rear,
        IReadOnlyList<Interval>[] Near,
        IReadOnlyList<Interval>[] Aisle,
        int N12,
        int ND,
        int NNear,
        int NS)
    {
        private IReadOnlyList<Interval> At(IReadOnlyList<Interval>[] values, int index) =>
            index >= 0 && index <= Field.K ? values[index] : Array.Empty<Interval>();

        /// <summary>Stall row starting at grid line i, aisle above it.</summary>
        public IReadOnlyList<Interval> RowWithAisleAbove(int i) =>
            IntervalSet.Intersect(
                IntervalSet.Intersect(At(Rear, i), IntervalSet.Shrink(At(Near, i + N12), Parameters.WallOffset)),
                At(Aisle, i + ND));

        /// <summary>Stall row starting at grid line i, aisle below it.</summary>
        public IReadOnlyList<Interval> RowWithAisleBelow(int i) =>
            IntervalSet.Intersect(
                IntervalSet.Intersect(At(Rear, i + NNear), IntervalSet.Shrink(At(Near, i), Parameters.WallOffset)),
                At(Aisle, i - NS));
    }
}
