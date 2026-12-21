using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Core.Layout;

/// <summary>
/// PK_OPT layout engine - port of PKMAX v1.5 stages A-C:
///   A. row directions, banded DP with 8 module types
///      (perpendicular / parallel rows, obstacles with PKMAX clearances);
///   B. stall / aisle widths - instead of the PKMAX global W, every
///      module chooses its aisle option and every row is widened to
///      the widest stall that keeps its count;
///   C. cross aisles, openings with access aisles, connected network
///      (two-way: any connected network; one-way: loops only, no dead
///      ends), unconnected openings are penalised.
/// Traffic follows the openings: any two-way opening makes the
/// facility two-way, otherwise it is one-way.
/// </summary>
public static class ParkingLayoutEngine
{
    public static ParkingLayoutResult Run(ParkingInput input, Action<string>? log = null)
    {
        ArgumentNullException.ThrowIfNull(input);

        if (input.Openings.Count == 0)
        {
            throw new ArgumentException("At least one opening is required.", nameof(input));
        }

        if (input.Angles.Count == 0)
        {
            throw new ArgumentException("At least one row direction is required.", nameof(input));
        }

        TrafficMode traffic = input.Openings.Any(o => o.Kind == OpeningKind.TwoWay)
            ? TrafficMode.TwoWay
            : TrafficMode.OneWay;

        log?.Invoke($"Traffic: {traffic} (derived from the openings)");
        log?.Invoke("A. Directions (rows only, before connectivity):");

        List<(int Count, double Angle)> raw = new List<(int, double)>();

        foreach (double angle in input.Angles)
        {
            LayoutRun run = new LayoutRun(input, traffic, angle);
            int count = run.RawCount();
            raw.Add((count, angle));
            log?.Invoke($"  angle {Degrees(angle):0.00} -> {count} stalls (unconnected)");
        }

        raw.Sort((a, b) => b.Count.CompareTo(a.Count));

        List<double> chosen = new List<double> { raw[0].Angle };

        foreach ((int Count, double Angle) candidate in raw)
        {
            if (chosen.Count == 1 && Perpendicular(chosen[0], candidate.Angle))
            {
                chosen.Add(candidate.Angle);
            }
        }

        log?.Invoke("C. Connected network (cross aisles, openings):");

        LayoutRun? bestRun = null;
        List<double> bestSpines = new List<double>();
        long bestScore = long.MinValue;

        foreach (double angle in chosen)
        {
            LayoutRun run = new LayoutRun(input, traffic, angle);
            log?.Invoke($"  angle {Degrees(angle):0.00}:");
            (long score, List<double> spines) = run.SearchSpines(log);

            if (bestRun is null || score > bestScore)
            {
                bestRun = run;
                bestScore = score;
                bestSpines = spines;
            }
        }

        bestRun!.Apply(bestSpines);
        return bestRun.BuildResult(traffic, bestSpines.Count);
    }

    public static double Degrees(double radians) => radians * 180.0 / Math.PI;

    private static bool Perpendicular(double a, double b)
    {
        double d = Math.Abs(a - b) % Math.PI;
        return Math.Abs(d - Math.PI / 2.0) < 0.01;
    }
}

/// <summary>One row direction: bands, DP, layout, cross aisles and connectivity.</summary>
internal sealed class LayoutRun
{
    private const long Tie = 1_000_000;
    private const long GatePenalty = 100_000;
    private const double Step = 0.1;
    private const double MinPass = 3.0;
    private const double WallGap = 0.3;
    private const double FilletRadius = ParkingParameters.MinimumInnerRadius;
    private const double Taper = ParkingParameters.ParallelTaperLength;
    private const double ParallelLength = ParkingParameters.ParallelStallLength;
    private const double GateHalf = ParkingParameters.OpeningDiameter / 2.0;
    private const double CountTolerance = 1e-6;
    private const int SpineCandidates = 10;

    private readonly LocalFrame frame;
    private readonly StripField field;
    private readonly int k;
    private readonly int n12;
    private readonly int nD;
    private readonly int nNear;
    private readonly int nP;
    private readonly int nSp;
    private readonly double mainAxis;
    private readonly double columnClearance;
    private readonly double minimumWallOffset;
    private readonly TrafficMode traffic;
    private readonly IReadOnlyList<Interval>[] fr;
    private readonly IReadOnlyList<Interval>[] fn;
    private readonly IReadOnlyList<Interval>[] fp;
    private readonly IReadOnlyList<Interval>[] fsp;
    private readonly List<Lane> lanes = new List<Lane>();
    private readonly double[] tableWidths;
    private readonly List<Obstacle> realObstacles;
    private readonly List<Obstacle> gateObstacles = new List<Obstacle>();
    private readonly List<GateInfo> gates = new List<GateInfo>();
    private readonly Rule?[] rearRules;
    private readonly Rule?[] parallelRules;

    private readonly List<BoundingBox> spineRects = new List<BoundingBox>();
    private readonly List<Obstacle> spineObstacles = new List<Obstacle>();
    private List<Group> lastGroups = new List<Group>();
    private Connection lastConnection = new Connection(0, new List<Group>(), 0, 0);
    private BoundingBox?[] lastAccess = Array.Empty<BoundingBox?>();

    public LayoutRun(ParkingInput input, TrafficMode traffic, double angle)
    {
        this.traffic = traffic;
        frame = new LocalFrame(input.Boundary.Vertices[0], angle);
        Polygon2 local = new Polygon2(input.Boundary.Vertices.Select(frame.ToLocal));
        field = new StripField(local, Step);
        k = field.K;

        ParkingParameters general = ParkingParameters.Create(input.Level, AisleWidthTable.MinimumStallWidth(input.Level), traffic);
        mainAxis = general.MainAxisWidth;
        columnClearance = general.ColumnClearance;
        minimumWallOffset = general.WallOffset;

        n12 = field.StepsFor(ParkingParameters.RearStrip);
        nD = field.StepsFor(ParkingParameters.StallDepth);
        nNear = nD - n12;
        nP = field.StepsFor(general.ParallelStallWidth);
        nSp = field.StepsFor(general.ParallelAisleWidth);

        fr = field.FreeForAll(n12);
        fn = field.FreeForAll(nNear);
        fp = field.FreeForAll(nP);
        fsp = field.FreeForAll(nSp);

        Dictionary<int, IReadOnlyList<Interval>[]> strips = new Dictionary<int, IReadOnlyList<Interval>[]>();

        foreach (AisleOption option in AisleOptions.Create(input.Level, traffic))
        {
            int nS = field.StepsFor(option.AisleWidth);

            if (!strips.TryGetValue(nS, out IReadOnlyList<Interval>[]? strip))
            {
                strip = field.FreeForAll(nS);
                strips[nS] = strip;
            }

            lanes.Add(new Lane(option, nS, strip));
        }

        tableWidths = AisleWidthTable.Rows(input.Level).Select(r => r.StallWidth).ToArray();
        realObstacles = input.Obstacles.Select(o => o.Transform(frame.ToLocal)).ToList();

        rearRules = Rules((ObstacleKind.Core, 0.5, 0.5), (ObstacleKind.Mamad, 0, 0), (ObstacleKind.Column, 0, 0), (ObstacleKind.Spine, 0, 0), (ObstacleKind.Gate, 0, 0));
        parallelRules = Rules((ObstacleKind.Core, 0.5, 0.5), (ObstacleKind.Mamad, 0, 0.5), (ObstacleKind.Column, 0, 0.5), (ObstacleKind.Spine, 0, 0), (ObstacleKind.Gate, 0, 0));

        foreach (Opening opening in input.Openings)
        {
            Vec2 c = frame.ToLocal(opening.Center);
            double cs = Math.Cos(angle);
            double sn = Math.Sin(angle);
            Vec2 n = new Vec2(opening.InwardNormal.X * cs + opening.InwardNormal.Y * sn, opening.InwardNormal.Y * cs - opening.InwardNormal.X * sn);
            BoundingBox box = new BoundingBox(c.X - GateHalf, c.Y - GateHalf, c.X + GateHalf, c.Y + GateHalf);
            int axis = Math.Abs(n.Y) >= Math.Abs(n.X) ? 1 : 0;
            double dir = axis == 1 ? (n.Y > 0 ? 1.0 : -1.0) : (n.X > 0 ? 1.0 : -1.0);
            gates.Add(new GateInfo(opening, c, box, axis, dir, opening.AccessWidth / 2.0));
            gateObstacles.Add(new Obstacle(ObstacleKind.Gate, box.Corners));
        }
    }

    // ------------------------------------------------------------------ public steps

    public int RawCount()
    {
        Bands bands = ComputeBands(AllObstacles());
        Dp(bands, out int total);
        return total;
    }

    public long Apply(IReadOnlyList<double> spinePositions)
    {
        spineRects.Clear();
        spineObstacles.Clear();

        foreach (double xs in spinePositions)
        {
            foreach (BoundingBox piece in SpinePieces(xs))
            {
                spineRects.Add(piece);
                spineObstacles.Add(new Obstacle(ObstacleKind.Spine, piece.Corners));
            }
        }

        List<Obstacle> obstacles = AllObstacles();
        Bands bands = ComputeBands(obstacles);
        (int[] types, int[] laneIndex) = Dp(bands, out _);
        lastGroups = Layout(types, laneIndex, obstacles);
        lastConnection = Evaluate(lastGroups);
        return lastConnection.Score;
    }

    public (long Score, List<double> Spines) SearchSpines(Action<string>? log)
    {
        double lo = field.MinX + WallGap;
        double hi = field.MaxX - mainAxis - WallGap;
        List<double> candidates = new List<double>();
        List<double> gateCandidates = new List<double>();

        foreach (GateInfo g in gates)
        {
            double xs = g.Center.X - mainAxis / 2.0;

            if (xs > lo && xs < hi)
            {
                gateCandidates.Add(xs);
            }
        }

        candidates.AddRange(gateCandidates);

        for (int i = 0; i < SpineCandidates; i++)
        {
            candidates.Add(lo + (double)i / (SpineCandidates - 1) * Math.Max(0.0, hi - lo));
        }

        long best = Apply(Array.Empty<double>());
        List<double> bestList = new List<double>();
        log?.Invoke($"    no cross aisle   -> {ConnectionText()}");

        void Try(List<double> list)
        {
            long v = Apply(list);

            if (v > best)
            {
                best = v;
                bestList = list;
            }
        }

        bool Far(double xs, IEnumerable<double> others) => others.All(y => Math.Abs(xs - y) >= 2.0 * mainAxis);

        if (traffic == TrafficMode.TwoWay)
        {
            foreach (double xs in candidates)
            {
                Try(new List<double> { xs });
            }

            if (bestList.Count == 1)
            {
                double first = bestList[0];

                foreach (double xs in candidates)
                {
                    if (Far(xs, new[] { first }))
                    {
                        Try(new List<double> { first, xs });
                    }
                }
            }
        }
        else
        {
            Try(new List<double> { lo, hi });

            foreach (double xs in gateCandidates)
            {
                if (Far(xs, new[] { lo }))
                {
                    Try(new List<double> { lo, xs });
                }

                if (Far(xs, new[] { hi }))
                {
                    Try(new List<double> { xs, hi });
                }

                foreach (double ys in gateCandidates)
                {
                    if (xs < ys && Far(xs, new[] { ys }))
                    {
                        Try(new List<double> { xs, ys });
                    }
                }
            }

            if (bestList.Count > 0)
            {
                List<double> baseList = new List<double>(bestList);

                for (int i = 0; i < baseList.Count; i++)
                {
                    List<double> other = baseList.Where((_, j) => j != i).ToList();

                    foreach (double xs in candidates)
                    {
                        if (Far(xs, other))
                        {
                            Try(new List<double>(other) { xs });
                        }
                    }
                }

                foreach (double xs in candidates)
                {
                    if (Far(xs, baseList))
                    {
                        Try(new List<double>(baseList) { xs });
                    }
                }
            }
        }

        best = Apply(bestList);
        log?.Invoke($"    {bestList.Count} cross aisle(s) -> {ConnectionText()}");
        return (best, bestList);
    }

    public ParkingLayoutResult BuildResult(TrafficMode trafficMode, int crossAisles)
    {
        List<LayoutRect> stalls = new List<LayoutRect>();
        List<LayoutRect> parallel = new List<LayoutRect>();
        List<IReadOnlyList<Vec2>> tapers = new List<IReadOnlyList<Vec2>>();
        List<LayoutRect> aisles = new List<LayoutRect>();

        foreach (Group g in lastConnection.Groups)
        {
            aisles.Add(ToWorld(g.Rect));
            stalls.AddRange(g.Perpendicular.Select(ToWorld));
            parallel.AddRange(g.Parallel.Select(ToWorld));
            tapers.AddRange(g.Tapers.Select(t => (IReadOnlyList<Vec2>)t.Select(frame.ToWorld).ToList()));
        }

        List<OpeningResult> openings = new List<OpeningResult>();

        for (int i = 0; i < gates.Count; i++)
        {
            BoundingBox? access = lastAccess.Length > i ? lastAccess[i] : null;
            bool connected = GateConnected(i, lastConnection.Groups);

            if (access is not null)
            {
                aisles.Add(ToWorld(access.Value));
            }

            openings.Add(new OpeningResult(gates[i].Opening, access is null ? null : ToWorld(access.Value), connected));
        }

        int all = lastGroups.Sum(g => g.Count);
        int connectedStalls = lastConnection.Groups.Sum(g => g.Count);

        return new ParkingLayoutResult(frame.Angle, trafficMode, stalls, parallel, tapers, aisles, openings, crossAisles, all - connectedStalls);
    }

    // ------------------------------------------------------------------ bands

    private List<Obstacle> AllObstacles()
    {
        List<Obstacle> all = new List<Obstacle>(realObstacles.Count + gateObstacles.Count + spineObstacles.Count);
        all.AddRange(realObstacles);
        all.AddRange(gateObstacles);
        all.AddRange(spineObstacles);
        return all;
    }

    private Bands ComputeBands(List<Obstacle> obstacles)
    {
        Bands bands = new Bands(lanes.Count, k);

        for (int a = 0; a < lanes.Count; a++)
        {
            Lane lane = lanes[a];
            double w = lane.Option.MinimumStallWidth;
            int[][] b = bands.Lane[a];

            for (int i = 0; i <= k; i++)
            {
                b[0][i] = CountPerpendicular(PerpendicularFree(i, true, lane, w, obstacles), w);
                b[1][i] = CountPerpendicular(PerpendicularFree(i, false, lane, w, obstacles), w);
                b[2][i] = CountParallel(ParallelFree(i, true, lane.Aisle, lane.NS, obstacles));
                b[3][i] = CountParallel(ParallelFree(i, false, lane.Aisle, lane.NS, obstacles));
            }
        }

        for (int i = 0; i <= k; i++)
        {
            bands.Shared[0][i] = CountParallel(ParallelFree(i, true, fsp, nSp, obstacles));
            bands.Shared[1][i] = CountParallel(ParallelFree(i, false, fsp, nSp, obstacles));
        }

        return bands;
    }

    private IReadOnlyList<Interval> PerpendicularFree(int i, bool aisleAbove, Lane lane, double stallWidth, List<Obstacle> obstacles)
    {
        double e = ParkingParameters.WallOffsetFor(stallWidth);
        int kr, kn, ka;

        if (aisleAbove)
        {
            kr = i;
            kn = i + n12;
            ka = i + nD;
        }
        else
        {
            kn = i;
            kr = i + nNear;
            ka = i - lane.NS;
        }

        IReadOnlyList<Interval> free = IntervalSet.Intersect(
            IntervalSet.Intersect(At(fr, kr), IntervalSet.Shrink(At(fn, kn), e)),
            At(lane.Aisle, ka));

        if (free.Count == 0 || obstacles.Count == 0)
        {
            return free;
        }

        List<Interval> blocks = new List<Interval>();
        AddBlocks(blocks, obstacles, field.Y(kr), field.Y(kr + n12), rearRules);
        AddBlocks(blocks, obstacles, field.Y(kn), field.Y(kn + nNear), NearRules(e));
        AddBlocks(blocks, obstacles, field.Y(ka), field.Y(ka + lane.NS), AisleRules(e));
        return IntervalSet.Subtract(free, blocks);
    }

    private IReadOnlyList<Interval> ParallelFree(int i, bool aisleAbove, IReadOnlyList<Interval>[] aisle, int nA, List<Obstacle> obstacles)
    {
        int ka = aisleAbove ? i + nP : i - nA;
        IReadOnlyList<Interval> free = IntervalSet.Intersect(At(fp, i), At(aisle, ka));

        if (free.Count == 0 || obstacles.Count == 0)
        {
            return free;
        }

        List<Interval> blocks = new List<Interval>();
        AddBlocks(blocks, obstacles, field.Y(i), field.Y(i + nP), parallelRules);
        AddBlocks(blocks, obstacles, field.Y(ka), field.Y(ka + nA), AisleRules(minimumWallOffset));
        return IntervalSet.Subtract(free, blocks);
    }

    private static int CountPerpendicular(IReadOnlyList<Interval> free, double width)
    {
        int n = 0;

        foreach (Interval iv in free)
        {
            n += (int)Math.Floor(iv.Length / width + CountTolerance);
        }

        return n;
    }

    private static int CountParallel(IReadOnlyList<Interval> free)
    {
        int n = 0;

        foreach (Interval iv in free)
        {
            int m = (int)Math.Floor((iv.Length - 2.0 * Taper) / ParallelLength + CountTolerance);

            if (m > 0)
            {
                n += m;
            }
        }

        return n;
    }

    // ------------------------------------------------------------------ DP

    private int Height(int type, int nS) => type switch
    {
        1 => 2 * nD + nS,
        2 or 3 => nD + nS,
        4 or 5 => nD + nS + nP,
        6 => 2 * nP + nSp,
        _ => nP + nSp
    };

    private List<(int Band, int K)> ModuleBands(int type, int i, int nS) => type switch
    {
        1 => [(0, i), (1, i + nD + nS)],
        2 => [(0, i)],
        3 => [(1, i + nS)],
        4 => [(0, i), (3, i + nD + nS)],
        5 => [(2, i), (1, i + nP + nS)],
        6 => [(4, i), (5, i + nP + nSp)],
        7 => [(4, i)],
        _ => [(5, i + nSp)]
    };

    private int BandValue(Bands bands, int band, int i, int lane)
    {
        if (i < 0 || i > k)
        {
            return 0;
        }

        return band switch
        {
            4 => bands.Shared[0][i],
            5 => bands.Shared[1][i],
            _ => lane >= 0 ? bands.Lane[lane][band][i] : 0
        };
    }

    private (int[] Types, int[] Lanes) Dp(Bands bands, out int total)
    {
        long[] best = new long[k + 2];
        int[] types = new int[k + 2];
        int[] laneIndex = new int[k + 2];

        for (int i = k; i >= 0; i--)
        {
            best[i] = best[i + 1];
            types[i] = 0;
            laneIndex[i] = -1;

            for (int a = -1; a < lanes.Count; a++)
            {
                int first = a < 0 ? 6 : 1;
                int last = a < 0 ? 8 : 5;
                int nS = a < 0 ? 0 : lanes[a].NS;
                int aisleSteps = a < 0 ? nSp : nS;

                for (int type = first; type <= last; type++)
                {
                    int count = 0;

                    foreach ((int band, int kk) in ModuleBands(type, i, nS))
                    {
                        count += BandValue(bands, band, kk, a);
                    }

                    if (count == 0)
                    {
                        continue;
                    }

                    int height = Height(type, nS);
                    long rest = i + height <= k + 1 ? best[i + height] : 0;
                    long value = count * Tie + aisleSteps + rest;

                    if (value > best[i])
                    {
                        best[i] = value;
                        types[i] = type;
                        laneIndex[i] = a;
                    }
                }
            }
        }

        total = (int)(best[0] / Tie);
        return (types, laneIndex);
    }

    // ------------------------------------------------------------------ layout

    private List<Group> Layout(int[] types, int[] laneIndex, List<Obstacle> obstacles)
    {
        List<Group> groups = new List<Group>();
        int i = 0;

        while (i <= k)
        {
            int type = types[i];

            if (type == 0)
            {
                i++;
                continue;
            }

            int a = laneIndex[i];
            int nS = a < 0 ? 0 : lanes[a].NS;

            foreach ((int band, int kk) in ModuleBands(type, i, nS))
            {
                groups.AddRange(LayoutBand(band, kk, a, obstacles));
            }

            i += Height(type, nS);
        }

        groups = MergeGroups(groups);

        foreach (Group g in groups)
        {
            g.Perpendicular.RemoveAll(s => FilletConflict(s, g.Rect));
        }

        List<BoundingBox> aisleRects = groups.Select(g => g.Rect).Concat(spineRects).ToList();
        lastAccess = new BoundingBox?[gates.Count];

        for (int gi = 0; gi < gates.Count; gi++)
        {
            BoundingBox? access = AccessRect(gates[gi], aisleRects);

            if (access is not null && access.Value.Area > 0.01)
            {
                lastAccess[gi] = access;
            }
        }

        List<BoundingBox> accessList = lastAccess.Where(x => x is not null).Select(x => x!.Value).ToList();

        if (accessList.Count > 0)
        {
            foreach (Group g in groups)
            {
                g.Perpendicular.RemoveAll(s => accessList.Any(a => RectOverlap(s, a)));
                g.Parallel.RemoveAll(s => accessList.Any(a => RectOverlap(s, a)));
            }
        }

        foreach (BoundingBox spine in spineRects)
        {
            groups.Add(new Group(spine) { IsSpine = true });
        }

        return groups;
    }

    private List<Group> LayoutBand(int band, int kk, int a, List<Obstacle> obstacles)
    {
        List<Item> items = new List<Item>();
        IReadOnlyList<Interval> aisleFree;
        double ya0;
        double ya1;

        if (band < 2)
        {
            Lane lane = lanes[a];
            bool above = band == 0;
            double minimum = lane.Option.MinimumStallWidth;
            int target = CountPerpendicular(PerpendicularFree(kk, above, lane, minimum, obstacles), minimum);
            double width = minimum;

            if (target > 0)
            {
                foreach (double candidate in tableWidths)
                {
                    if (candidate <= minimum + 1e-9)
                    {
                        continue;
                    }

                    if (CountPerpendicular(PerpendicularFree(kk, above, lane, candidate, obstacles), candidate) < target)
                    {
                        break;
                    }

                    width = candidate;
                }
            }

            double yb0 = field.Y(kk);
            double yb1 = field.Y(kk + nD);

            foreach (Interval iv in PerpendicularFree(kk, above, lane, width, obstacles))
            {
                int n = (int)Math.Floor(iv.Length / width + CountTolerance);

                if (n <= 0)
                {
                    continue;
                }

                Item item = new Item(iv.Low, iv.Low + n * width);

                for (int j = 0; j < n; j++)
                {
                    item.Perpendicular.Add(new BoundingBox(iv.Low + j * width, yb0, iv.Low + (j + 1) * width, yb1));
                }

                items.Add(item);
            }

            int ka = above ? kk + nD : kk - lane.NS;
            ya0 = field.Y(ka);
            ya1 = field.Y(ka + lane.NS);
            aisleFree = SubtractAisleBlocks(At(lane.Aisle, ka), obstacles, ya0, ya1);
        }
        else
        {
            bool above = band % 2 == 0;
            IReadOnlyList<Interval>[] aisle = band < 4 ? lanes[a].Aisle : fsp;
            int nA = band < 4 ? lanes[a].NS : nSp;
            double yb0 = field.Y(kk);
            double yb1 = field.Y(kk + nP);
            double yw = above ? yb0 : yb1;
            double dir = above ? 1.0 : -1.0;

            foreach (Interval iv in ParallelFree(kk, above, aisle, nA, obstacles))
            {
                int n = (int)Math.Floor((iv.Length - 2.0 * Taper) / ParallelLength + CountTolerance);

                if (n <= 0)
                {
                    continue;
                }

                double x0 = iv.Low + Taper;
                double x1 = x0 + n * ParallelLength;
                Item item = new Item(x0 - Taper, x1 + Taper);

                for (int j = 0; j < n; j++)
                {
                    item.Parallel.Add(new BoundingBox(x0 + j * ParallelLength, yb0, x0 + (j + 1) * ParallelLength, yb1));
                }

                item.Tapers.Add([new Vec2(x0 - Taper, yw), new Vec2(x0, yw), new Vec2(x0, yw + dir * Taper)]);
                item.Tapers.Add([new Vec2(x1 + Taper, yw), new Vec2(x1, yw), new Vec2(x1, yw + dir * Taper)]);
                items.Add(item);
            }

            int ka = above ? kk + nP : kk - nA;
            ya0 = field.Y(ka);
            ya1 = field.Y(ka + nA);
            aisleFree = SubtractAisleBlocks(At(aisle, ka), obstacles, ya0, ya1);
        }

        return GroupByAisle(aisleFree, items, ya0, ya1);
    }

    private IReadOnlyList<Interval> SubtractAisleBlocks(IReadOnlyList<Interval> free, List<Obstacle> obstacles, double ya0, double ya1)
    {
        List<Interval> blocks = new List<Interval>();
        AddBlocks(blocks, obstacles, ya0, ya1, AisleRules(minimumWallOffset));
        return IntervalSet.Subtract(free, blocks);
    }

    private List<Group> GroupByAisle(IReadOnlyList<Interval> aisleFree, List<Item> items, double ya0, double ya1)
    {
        foreach (BoundingBox spine in spineRects)
        {
            if (spine.MinY < ya1 && spine.MaxY > ya0)
            {
                aisleFree = IntervalSet.Subtract(aisleFree, spine.MinX, spine.MaxX);
            }
        }

        List<Group> result = new List<Group>();

        foreach (Interval iv in aisleFree)
        {
            Group g = new Group(new BoundingBox(iv.Low, ya0, iv.High, ya1));

            foreach (Item item in items)
            {
                double mid = 0.5 * (item.Low + item.High);

                if (mid >= iv.Low && mid <= iv.High)
                {
                    g.Perpendicular.AddRange(item.Perpendicular);
                    g.Parallel.AddRange(item.Parallel);
                    g.Tapers.AddRange(item.Tapers);
                }
            }

            if (g.Count > 0)
            {
                result.Add(g);
            }
        }

        return result;
    }

    private static List<Group> MergeGroups(List<Group> groups)
    {
        List<Group> result = new List<Group>();

        foreach (Group g in groups)
        {
            Group? hit = result.FirstOrDefault(h => SameRect(h.Rect, g.Rect));

            if (hit is null)
            {
                result.Add(g);
            }
            else
            {
                hit.Perpendicular.AddRange(g.Perpendicular);
                hit.Parallel.AddRange(g.Parallel);
                hit.Tapers.AddRange(g.Tapers);
            }
        }

        return result;
    }

    /// <summary>Stalls inside the R3.0 turning zone where an aisle meets a cross aisle (pk:fillet-bad).</summary>
    private bool FilletConflict(BoundingBox s, BoundingBox h)
    {
        bool above = Math.Abs(s.MinY - h.MaxY) < 0.05;
        bool below = Math.Abs(s.MaxY - h.MinY) < 0.05;

        if (!above && !below)
        {
            return false;
        }

        foreach (BoundingBox v in spineRects)
        {
            if (!Adjacent(h, v))
            {
                continue;
            }

            bool continues = above ? v.MaxY > h.MaxY + 0.05 : v.MinY < h.MinY - 0.05;

            if (!continues)
            {
                continue;
            }

            if ((Math.Abs(h.MinX - v.MaxX) < 0.05 && s.MinX >= v.MaxX - 0.05 && s.MinX - v.MaxX < FilletRadius)
                || (Math.Abs(h.MaxX - v.MinX) < 0.05 && s.MaxX <= v.MinX + 0.05 && v.MinX - s.MaxX < FilletRadius))
            {
                return true;
            }
        }

        return false;
    }

    // ------------------------------------------------------------------ openings and cross aisles

    private static BoundingBox? AccessRect(GateInfo g, List<BoundingBox> aisles)
    {
        Vec2 c = g.Center;
        double s0 = g.Axis == 1 ? c.X - g.HalfWidth : c.Y - g.HalfWidth;
        double s1 = g.Axis == 1 ? c.X + g.HalfWidth : c.Y + g.HalfWidth;
        double centre = g.Axis == 1 ? c.Y : c.X;
        double? best = null;

        foreach (BoundingBox a in aisles)
        {
            double overlap = g.Axis == 1
                ? Math.Min(s1, a.MaxX) - Math.Max(s0, a.MinX)
                : Math.Min(s1, a.MaxY) - Math.Max(s0, a.MinY);

            if (overlap < MinPass)
            {
                continue;
            }

            double near = g.Axis == 1 ? (g.Dir > 0 ? a.MinY : a.MaxY) : (g.Dir > 0 ? a.MinX : a.MaxX);
            double far = g.Axis == 1 ? (g.Dir > 0 ? a.MaxY : a.MinY) : (g.Dir > 0 ? a.MaxX : a.MinX);

            if (g.Dir * (far - centre) > 0.0 && (best is null || g.Dir * near < g.Dir * best.Value))
            {
                best = near;
            }
        }

        if (best is null)
        {
            return null;
        }

        double b = best.Value;

        if (g.Axis == 1)
        {
            return g.Dir > 0
                ? new BoundingBox(s0, c.Y, s1, Math.Max(c.Y, b))
                : new BoundingBox(s0, Math.Min(c.Y, b), s1, c.Y);
        }

        return g.Dir > 0
            ? new BoundingBox(c.X, s0, Math.Max(c.X, b), s1)
            : new BoundingBox(Math.Min(c.X, b), s0, c.X, s1);
    }

    private List<BoundingBox> SpinePieces(double xs)
    {
        double xe = xs + mainAxis;
        List<BoundingBox> pieces = new List<BoundingBox>();
        int start = -1;

        for (int i = 0; i <= k; i++)
        {
            bool ok = false;

            if (i < k && IntervalSet.Contains(field.Free(i, i + 1), xs - WallGap, xe + WallGap))
            {
                List<Interval> blocks = new List<Interval>();
                AddBlocks(blocks, realObstacles, field.Y(i), field.Y(i + 1), AisleRules(minimumWallOffset));
                ok = !IntervalSet.Overlaps(blocks, xs, xe);
            }

            if (ok && start < 0)
            {
                start = i;
            }
            else if (!ok && start >= 0)
            {
                if ((i - start) * Step >= mainAxis)
                {
                    pieces.Add(new BoundingBox(xs, field.Y(start), xe, field.Y(i)));
                }

                start = -1;
            }
        }

        return pieces;
    }

    // ------------------------------------------------------------------ connectivity

    private Connection Evaluate(List<Group> groups)
    {
        int n = groups.Count;
        List<int>[] neighbours = new List<int>[n];

        for (int i = 0; i < n; i++)
        {
            neighbours[i] = new List<int>();

            for (int j = 0; j < n; j++)
            {
                if (i != j && Adjacent(groups[i].Rect, groups[j].Rect))
                {
                    neighbours[i].Add(j);
                }
            }
        }

        bool[] alive = Enumerable.Repeat(true, n).ToArray();
        HashSet<(int, int)> blocked = new HashSet<(int, int)>();

        if (traffic == TrafficMode.OneWay)
        {
            Prune(neighbours, alive);

            for (int i = 0; i < n; i++)
            {
                if (!alive[i])
                {
                    continue;
                }

                foreach (int j in neighbours[i])
                {
                    if (i < j && alive[j] && !Reachable(i, j, neighbours, alive, blocked, (i, j)))
                    {
                        blocked.Add((i, j));
                    }
                }
            }
        }

        bool[] done = new bool[n];
        Connection? best = null;

        for (int i = 0; i < n; i++)
        {
            if (!alive[i] || done[i])
            {
                continue;
            }

            List<int> component = Component(i, neighbours, alive, blocked);
            List<Group> members = new List<Group>();
            int stalls = 0;

            foreach (int m in component)
            {
                done[m] = true;
                members.Add(groups[m]);
                stalls += groups[m].Count;
            }

            int connectedGates = 0;

            for (int gi = 0; gi < gates.Count; gi++)
            {
                if (GateConnected(gi, members))
                {
                    connectedGates++;
                }
            }

            long score = stalls - GatePenalty * (gates.Count - connectedGates);

            if (best is null || score > best.Score)
            {
                best = new Connection(score, members, stalls, connectedGates);
            }
        }

        return best ?? new Connection(-GatePenalty * gates.Count, new List<Group>(), 0, 0);
    }

    private bool GateConnected(int gi, List<Group> members)
    {
        BoundingBox? access = lastAccess.Length > gi ? lastAccess[gi] : null;

        foreach (Group g in members)
        {
            if (Adjacent(gates[gi].Box, g.Rect) || (access is not null && Adjacent(access.Value, g.Rect)))
            {
                return true;
            }
        }

        return false;
    }

    private static void Prune(List<int>[] neighbours, bool[] alive)
    {
        bool changed = true;

        while (changed)
        {
            changed = false;

            for (int i = 0; i < neighbours.Length; i++)
            {
                if (alive[i] && neighbours[i].Count(j => alive[j]) <= 1)
                {
                    alive[i] = false;
                    changed = true;
                }
            }
        }
    }

    private static bool EdgeBlocked(int a, int b, HashSet<(int, int)> blocked) =>
        blocked.Contains((a, b)) || blocked.Contains((b, a));

    private static bool Reachable(int from, int to, List<int>[] neighbours, bool[] alive, HashSet<(int, int)> blocked, (int, int) skip)
    {
        HashSet<int> seen = new HashSet<int> { from };
        Stack<int> stack = new Stack<int>();
        stack.Push(from);

        while (stack.Count > 0)
        {
            int current = stack.Pop();

            foreach (int next in neighbours[current])
            {
                if (!alive[next] || seen.Contains(next) || EdgeBlocked(current, next, blocked))
                {
                    continue;
                }

                if ((current == skip.Item1 && next == skip.Item2) || (current == skip.Item2 && next == skip.Item1))
                {
                    continue;
                }

                if (next == to)
                {
                    return true;
                }

                seen.Add(next);
                stack.Push(next);
            }
        }

        return false;
    }

    private static List<int> Component(int start, List<int>[] neighbours, bool[] alive, HashSet<(int, int)> blocked)
    {
        List<int> result = new List<int> { start };
        HashSet<int> seen = new HashSet<int> { start };
        Stack<int> stack = new Stack<int>();
        stack.Push(start);

        while (stack.Count > 0)
        {
            int current = stack.Pop();

            foreach (int next in neighbours[current])
            {
                if (alive[next] && !seen.Contains(next) && !EdgeBlocked(current, next, blocked))
                {
                    seen.Add(next);
                    result.Add(next);
                    stack.Push(next);
                }
            }
        }

        return result;
    }

    private string ConnectionText() =>
        $"{lastConnection.Stalls} connected, openings {lastConnection.Gates}/{gates.Count}";

    // ------------------------------------------------------------------ helpers

    private IReadOnlyList<Interval> At(IReadOnlyList<Interval>[] values, int index) =>
        index >= 0 && index <= k ? values[index] : Array.Empty<Interval>();

    private Rule?[] NearRules(double e) =>
        Rules((ObstacleKind.Core, 0.5, 0.5 + e), (ObstacleKind.Mamad, 0, e), (ObstacleKind.Column, 0, e), (ObstacleKind.Spine, 0, 0), (ObstacleKind.Gate, 0, 0));

    private Rule?[] AisleRules(double e) =>
        Rules((ObstacleKind.Core, 0.5, 0.5), (ObstacleKind.Mamad, 0.5, 0.5), (ObstacleKind.Column, columnClearance, e + 0.01));

    private static Rule?[] Rules(params (ObstacleKind Kind, double Dy, double Dx)[] rules)
    {
        Rule?[] result = new Rule?[5];

        foreach ((ObstacleKind kind, double dy, double dx) in rules)
        {
            result[(int)kind] = new Rule(dy, dx);
        }

        return result;
    }

    private static void AddBlocks(List<Interval> blocks, List<Obstacle> obstacles, double ya, double yb, Rule?[] rules)
    {
        foreach (Obstacle o in obstacles)
        {
            Rule? rule = rules[(int)o.Kind];

            if (rule is null)
            {
                continue;
            }

            double lo = ya - rule.Value.Dy;
            double hi = yb + rule.Value.Dy;

            if (o.Box.MinY >= hi || o.Box.MaxY <= lo)
            {
                continue;
            }

            Interval? xr = o.XRange(lo, hi);

            if (xr is not null)
            {
                blocks.Add(new Interval(xr.Value.Low - rule.Value.Dx, xr.Value.High + rule.Value.Dx));
            }
        }
    }

    private static bool Adjacent(BoundingBox a, BoundingBox b)
    {
        double gx = Math.Max(a.MinX, b.MinX) - Math.Min(a.MaxX, b.MaxX);
        double gy = Math.Max(a.MinY, b.MinY) - Math.Min(a.MaxY, b.MaxY);
        return gx <= 0.05 && gy <= 0.05 && Math.Max(-gx, -gy) >= MinPass;
    }

    private static bool RectOverlap(BoundingBox a, BoundingBox b) =>
        a.MinX + 0.05 < b.MaxX && a.MaxX - 0.05 > b.MinX && a.MinY + 0.05 < b.MaxY && a.MaxY - 0.05 > b.MinY;

    private static bool SameRect(BoundingBox a, BoundingBox b) =>
        Math.Abs(a.MinX - b.MinX) < 0.01 && Math.Abs(a.MinY - b.MinY) < 0.01
        && Math.Abs(a.MaxX - b.MaxX) < 0.01 && Math.Abs(a.MaxY - b.MaxY) < 0.01;

    private LayoutRect ToWorld(BoundingBox r) =>
        new LayoutRect(
            frame.ToWorld(new Vec2(r.MinX, r.MinY)),
            frame.ToWorld(new Vec2(r.MaxX, r.MinY)),
            frame.ToWorld(new Vec2(r.MaxX, r.MaxY)),
            frame.ToWorld(new Vec2(r.MinX, r.MaxY)));

    // ------------------------------------------------------------------ types

    private readonly record struct Rule(double Dy, double Dx);

    private sealed record GateInfo(Opening Opening, Vec2 Center, BoundingBox Box, int Axis, double Dir, double HalfWidth);

    private sealed record Connection(long Score, List<Group> Groups, int Stalls, int Gates);

    private sealed class Lane
    {
        public Lane(AisleOption option, int ns, IReadOnlyList<Interval>[] aisle)
        {
            Option = option;
            NS = ns;
            Aisle = aisle;
        }

        public AisleOption Option { get; }

        public int NS { get; }

        public IReadOnlyList<Interval>[] Aisle { get; }
    }

    private sealed class Bands
    {
        public Bands(int laneCount, int k)
        {
            Lane = new int[laneCount][][];

            for (int a = 0; a < laneCount; a++)
            {
                Lane[a] = new int[4][];

                for (int b = 0; b < 4; b++)
                {
                    Lane[a][b] = new int[k + 1];
                }
            }

            Shared = [new int[k + 1], new int[k + 1]];
        }

        public int[][][] Lane { get; }

        public int[][] Shared { get; }
    }

    private sealed class Item
    {
        public Item(double low, double high)
        {
            Low = low;
            High = high;
        }

        public double Low { get; }

        public double High { get; }

        public List<BoundingBox> Perpendicular { get; } = new List<BoundingBox>();

        public List<BoundingBox> Parallel { get; } = new List<BoundingBox>();

        public List<Vec2[]> Tapers { get; } = new List<Vec2[]>();
    }

    private sealed class Group
    {
        public Group(BoundingBox rect)
        {
            Rect = rect;
        }

        public BoundingBox Rect { get; }

        public bool IsSpine { get; init; }

        public List<BoundingBox> Perpendicular { get; } = new List<BoundingBox>();

        public List<BoundingBox> Parallel { get; } = new List<BoundingBox>();

        public List<Vec2[]> Tapers { get; } = new List<Vec2[]>();

        public int Count => Perpendicular.Count + Parallel.Count;
    }
}
