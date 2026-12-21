using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Core.Layout;

/// <summary>
/// Stage 2b row engine: perpendicular stall rows with optimized stall
/// and aisle widths (no obstacles, no connectivity yet).
///
/// In the local frame rows run along x. A perpendicular stall row is
/// 5.00 deep: a 1.20 rear strip (no wall offset, Sec. 9.2) and a 3.80
/// near strip that keeps e = (W - 1.80) / 2 from side walls (Sec. 9.1).
/// The aisle lies on the near side.
///
/// Width optimization (Table 3, parking calculator):
///   - every aisle option (S, Wmin) from <see cref="AisleOptions"/> is a
///     separate module family; the DP chooses the aisle per module;
///   - stall counts use Wmin, which gives the most stalls on any
///     length: n = floor((L - 2e) / W), identical to the calculator
///     formula floor(2 + (L - 2(W + e)) / W);
///   - on equal stall counts the DP prefers wider aisles;
///   - after the DP every row is widened to the widest table width that
///     keeps its stall count. A wider stall never needs a wider aisle.
///
/// Module types (bottom to top):
///   1  stalls | aisle | stalls
///   2  stalls | aisle
///   3  aisle  | stalls
/// </summary>
public static class RowLayoutEngine
{
    public const double DefaultStep = 0.1;

    private const double CountTolerance = 1e-6;
    private const double WidthTolerance = 1e-9;
    private const long TieScale = 1_000_000;

    public static RowLayoutResult Run(
        Polygon2 worldBoundary,
        ServiceLevel level,
        TrafficMode traffic,
        double angle,
        double step = DefaultStep)
    {
        ArgumentNullException.ThrowIfNull(worldBoundary);

        LocalFrame frame = new LocalFrame(worldBoundary.Vertices[0], angle);
        Polygon2 local = new Polygon2(worldBoundary.Vertices.Select(frame.ToLocal));
        StripField field = new StripField(local, step);

        int n12 = field.StepsFor(ParkingParameters.RearStrip);
        int nD = field.StepsFor(ParkingParameters.StallDepth);
        int nNear = nD - n12;
        int k = field.K;

        RowContext context = new RowContext(field, field.FreeForAll(n12), field.FreeForAll(nNear), n12, nD, nNear);
        double[] tableWidths = AisleWidthTable.Rows(level).Select(r => r.StallWidth).ToArray();
        Dictionary<int, IReadOnlyList<Interval>[]> aisleStrips = new Dictionary<int, IReadOnlyList<Interval>[]>();
        List<Lane> lanes = new List<Lane>();

        foreach (AisleOption option in AisleOptions.Create(level, traffic))
        {
            int nS = field.StepsFor(option.AisleWidth);

            if (!aisleStrips.TryGetValue(nS, out IReadOnlyList<Interval>[]? strip))
            {
                strip = field.FreeForAll(nS);
                aisleStrips[nS] = strip;
            }

            Lane lane = new Lane(option, nS, strip, new int[k + 1], new int[k + 1]);
            double w = option.MinimumStallWidth;

            for (int i = 0; i <= k; i++)
            {
                lane.CountAbove[i] = CountStalls(context.RowWithAisleAbove(i, lane, w), w);
                lane.CountBelow[i] = CountStalls(context.RowWithAisleBelow(i, lane, w), w);
            }

            lanes.Add(lane);
        }

        // Score = stalls * TieScale + aisle steps: the most stalls first;
        // on equal stalls the wider aisles (better manoeuvring) win.
        long[] best = new long[k + 2];
        int[] choiceType = new int[k + 2];
        int[] choiceLane = new int[k + 2];

        for (int i = k; i >= 0; i--)
        {
            best[i] = best[i + 1];
            choiceType[i] = 0;

            for (int a = 0; a < lanes.Count; a++)
            {
                Lane lane = lanes[a];

                for (int type = 1; type <= 3; type++)
                {
                    int count = ModuleCount(type, i, lane, nD, k);

                    if (count == 0)
                    {
                        continue;
                    }

                    int height = Height(type, nD, lane.NS);
                    long rest = i + height <= k + 1 ? best[i + height] : 0;
                    long value = count * TieScale + lane.NS + rest;

                    if (value > best[i])
                    {
                        best[i] = value;
                        choiceType[i] = type;
                        choiceLane[i] = a;
                    }
                }
            }
        }

        List<LayoutRect> stalls = new List<LayoutRect>();
        List<LayoutRect> aisles = new List<LayoutRect>();
        List<RowInfo> rows = new List<RowInfo>();
        int index = 0;

        while (index <= k)
        {
            int type = choiceType[index];

            if (type == 0)
            {
                index++;
                continue;
            }

            Lane lane = lanes[choiceLane[index]];
            BuildModule(context, frame, lane, tableWidths, type, index, stalls, aisles, rows);
            index += Height(type, nD, lane.NS);
        }

        return new RowLayoutResult(angle, stalls.Count, stalls, aisles, rows);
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

    private static int Height(int type, int nD, int nS) => type == 1 ? 2 * nD + nS : nD + nS;

    private static int ModuleCount(int type, int i, Lane lane, int nD, int k)
    {
        int At(int[] values, int index) => index >= 0 && index <= k ? values[index] : 0;

        return type switch
        {
            1 => At(lane.CountAbove, i) + At(lane.CountBelow, i + nD + lane.NS),
            2 => At(lane.CountAbove, i),
            3 => At(lane.CountBelow, i + lane.NS),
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

    private static void BuildModule(
        RowContext c,
        LocalFrame frame,
        Lane lane,
        double[] tableWidths,
        int type,
        int i,
        List<LayoutRect> stalls,
        List<LayoutRect> aisles,
        List<RowInfo> rows)
    {
        List<Interval> aisleSpans = new List<Interval>();
        int aisleIndex = type == 3 ? i : i + c.ND;

        if (type is 1 or 2)
        {
            aisleSpans.AddRange(AddRow(c, frame, lane, tableWidths, i, aisleAbove: true, stalls, rows));
        }

        if (type == 1)
        {
            aisleSpans.AddRange(AddRow(c, frame, lane, tableWidths, i + c.ND + lane.NS, aisleAbove: false, stalls, rows));
        }

        if (type == 3)
        {
            aisleSpans.AddRange(AddRow(c, frame, lane, tableWidths, i + lane.NS, aisleAbove: false, stalls, rows));
        }

        double y0 = c.Field.Y(aisleIndex);
        double y1 = c.Field.Y(aisleIndex + lane.NS);

        foreach (Interval span in Merge(aisleSpans))
        {
            aisles.Add(ToWorld(frame, span.Low, y0, span.High, y1));
        }
    }

    /// <summary>
    /// Places one row. The stall count is fixed by the narrowest
    /// admissible width; the row then takes the widest table width
    /// that keeps that count.
    /// </summary>
    private static List<Interval> AddRow(
        RowContext c,
        LocalFrame frame,
        Lane lane,
        double[] tableWidths,
        int rowIndex,
        bool aisleAbove,
        List<LayoutRect> stalls,
        List<RowInfo> rows)
    {
        IReadOnlyList<Interval> Free(double w) => aisleAbove
            ? c.RowWithAisleAbove(rowIndex, lane, w)
            : c.RowWithAisleBelow(rowIndex, lane, w);

        List<Interval> spans = new List<Interval>();
        double minimum = lane.Option.MinimumStallWidth;
        int target = CountStalls(Free(minimum), minimum);

        if (target == 0)
        {
            return spans;
        }

        double width = minimum;

        foreach (double candidate in tableWidths)
        {
            if (candidate <= minimum + WidthTolerance)
            {
                continue;
            }

            if (CountStalls(Free(candidate), candidate) < target)
            {
                break;
            }

            width = candidate;
        }

        double y0 = c.Field.Y(rowIndex);
        double y1 = c.Field.Y(rowIndex + c.ND);
        int placed = 0;

        foreach (Interval interval in Free(width))
        {
            int n = (int)Math.Floor(interval.Length / width + CountTolerance);

            for (int j = 0; j < n; j++)
            {
                double x0 = interval.Low + j * width;
                stalls.Add(ToWorld(frame, x0, y0, x0 + width, y1));
            }

            if (n > 0)
            {
                spans.Add(new Interval(interval.Low, interval.Low + n * width));
                placed += n;
            }
        }

        rows.Add(new RowInfo(width, lane.Option.AisleWidth, placed));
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

    /// <summary>One aisle option with its strip data and row counts at Wmin.</summary>
    private sealed record Lane(
        AisleOption Option,
        int NS,
        IReadOnlyList<Interval>[] Aisle,
        int[] CountAbove,
        int[] CountBelow);

    private sealed record RowContext(
        StripField Field,
        IReadOnlyList<Interval>[] Rear,
        IReadOnlyList<Interval>[] Near,
        int N12,
        int ND,
        int NNear)
    {
        private IReadOnlyList<Interval> At(IReadOnlyList<Interval>[] values, int index) =>
            index >= 0 && index <= Field.K ? values[index] : Array.Empty<Interval>();

        /// <summary>Stall row starting at grid line i, aisle above it.</summary>
        public IReadOnlyList<Interval> RowWithAisleAbove(int i, Lane lane, double stallWidth) =>
            IntervalSet.Intersect(
                IntervalSet.Intersect(At(Rear, i), IntervalSet.Shrink(At(Near, i + N12), ParkingParameters.WallOffsetFor(stallWidth))),
                At(lane.Aisle, i + ND));

        /// <summary>Stall row starting at grid line i, aisle below it.</summary>
        public IReadOnlyList<Interval> RowWithAisleBelow(int i, Lane lane, double stallWidth) =>
            IntervalSet.Intersect(
                IntervalSet.Intersect(At(Rear, i + NNear), IntervalSet.Shrink(At(Near, i), ParkingParameters.WallOffsetFor(stallWidth))),
                At(lane.Aisle, i - lane.NS));
    }
}
