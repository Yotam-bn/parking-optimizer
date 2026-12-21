using System.Diagnostics;
using ParkingOptimizer.Core.Geometry;
using ParkingOptimizer.Core.Standards;

namespace ParkingOptimizer.Core.Layout;

/// <summary>Search settings of the network engine.</summary>
public sealed record NetworkOptions(double TimeBudgetSeconds = 8.0, int Seed = 20261221);

/// <summary>
/// Network-first layout engine (works for any boundary polygon).
///
/// 1. An aisle network is a set of straight aisle lines. Every line has
///    its own direction and its own aisle option (S, Wmin from Table 3).
///    A line is clipped to the parts of the boundary where the whole
///    aisle width fits and no obstacle blocks it ("pieces").
/// 2. Pieces that overlap form a connected network. Every opening is
///    joined by an access aisle (width by opening type, at most 6.20)
///    to the first piece in its inward direction. Only the component
///    with the most connected openings is kept; two-way traffic allows
///    dead ends, one-way traffic removes dead ends and penalises
///    bridges (no loop).
/// 3. Perpendicular stalls are placed on both sides of every piece, in
///    the direction of that piece: 5.00 deep, wall offset e from walls,
///    obstacle clearances as in PKMAX, never on another aisle, never in
///    the R3.0 turning zone at a junction, never over another stall.
///    Finally every row takes the widest stall width keeping its count.
/// 4. Simulated annealing moves, adds, removes and re-widths lines
///    (candidates: rows along every wall, combs in the dominant
///    directions, lines through the openings) to maximise the number
///    of connected stalls.
/// </summary>
public static class NetworkLayoutEngine
{
    public static ParkingLayoutResult Run(ParkingInput input, NetworkOptions? options = null, Action<string>? log = null)
    {
        ArgumentNullException.ThrowIfNull(input);

        if (input.Openings.Count == 0)
        {
            throw new ArgumentException("At least one opening is required.", nameof(input));
        }

        NetworkSearch search = new NetworkSearch(input, options ?? new NetworkOptions());
        return search.Optimize(log);
    }
}

internal sealed class NetworkSearch
{
    private const double Step = 0.1;
    private const double MinPass = 3.0;
    private const double Radius = ParkingParameters.MinimumInnerRadius;
    private const double GateHalf = ParkingParameters.OpeningDiameter / 2.0;
    private const long GatePenalty = 100_000;
    private const int BridgePenalty = 40;
    private const double CountTolerance = 1e-6;

    private readonly ParkingInput input;
    private readonly NetworkOptions options;
    private readonly TrafficMode traffic;
    private readonly Polygon2 boundary;
    private readonly List<Obstacle> worldObstacles;
    private readonly List<Frame> frames = new List<Frame>();
    private readonly List<AisleOption> lanes;
    private readonly int[] laneSteps;
    private readonly int[] laneMinWidthIndex;
    private readonly double[] tableWidths;
    private readonly int n12;
    private readonly int nD;
    private readonly int nNear;
    private readonly int nR;
    private readonly double columnClearance;
    private readonly double minimumWallOffset;
    private readonly List<Line> pool = new List<Line>();
    private readonly Random random;
    private readonly Dictionary<string, long> scoreCache = new Dictionary<string, long>();

    public NetworkSearch(ParkingInput input, NetworkOptions options)
    {
        this.input = input;
        this.options = options;
        boundary = input.Boundary;
        traffic = input.Openings.Any(o => o.Kind == OpeningKind.TwoWay) ? TrafficMode.TwoWay : TrafficMode.OneWay;
        random = new Random(options.Seed);

        ParkingParameters general = ParkingParameters.Create(input.Level, AisleWidthTable.MinimumStallWidth(input.Level), traffic);
        columnClearance = general.ColumnClearance;
        minimumWallOffset = general.WallOffset;

        n12 = Steps(ParkingParameters.RearStrip);
        nD = Steps(ParkingParameters.StallDepth);
        nNear = nD - n12;
        nR = Steps(Radius);

        lanes = AisleOptions.Create(input.Level, traffic).ToList();
        laneSteps = lanes.Select(l => Steps(l.AisleWidth)).ToArray();
        tableWidths = AisleWidthTable.Rows(input.Level).Select(r => r.StallWidth).ToArray();
        laneMinWidthIndex = lanes
            .Select(l => Array.FindIndex(tableWidths, w => Math.Abs(w - l.MinimumStallWidth) < 1e-9))
            .ToArray();

        worldObstacles = input.Obstacles.ToList();

        foreach (Opening opening in input.Openings)
        {
            BoundingBox box = new BoundingBox(opening.Center.X - GateHalf, opening.Center.Y - GateHalf, opening.Center.X + GateHalf, opening.Center.Y + GateHalf);
            worldObstacles.Add(new Obstacle(ObstacleKind.Gate, box.Corners));
        }

        BuildPool();
    }

    private static int Steps(double length) => (int)Math.Ceiling(length / Step - 1e-6);

    // ================================================================== search

    public ParkingLayoutResult Optimize(Action<string>? log)
    {
        Stopwatch watch = Stopwatch.StartNew();
        log?.Invoke($"Network engine: traffic {traffic}, {frames.Count} directions, {pool.Count} candidate aisle lines");

        List<List<Line>> starts = InitialNetworks();
        List<(long Score, List<Line> Lines)> scored = starts
            .Select(s => (Score(s), s))
            .OrderByDescending(s => s.Item1)
            .Take(4)
            .ToList();

        List<Line> best = scored[0].Lines;
        long bestScore = scored[0].Score;
        log?.Invoke($"  best start: {Describe(bestScore)}");

        double budget = Math.Max(0.5, options.TimeBudgetSeconds);
        double perStart = budget / scored.Count;
        int iterations = 0;

        foreach ((long startScore, List<Line> startLines) in scored)
        {
            List<Line> current = new List<Line>(startLines);
            long currentScore = startScore;
            double t0 = watch.Elapsed.TotalSeconds;

            while (true)
            {
                double fraction = (watch.Elapsed.TotalSeconds - t0) / perStart;

                if (fraction >= 1.0)
                {
                    break;
                }

                double temperature = 4.0 * Math.Pow(0.05, fraction);
                List<Line> candidate = Mutate(current);
                long candidateScore = Score(candidate);
                iterations++;

                double delta = candidateScore - currentScore;

                if (delta >= 0 || random.NextDouble() < Math.Exp(delta / temperature))
                {
                    current = candidate;
                    currentScore = candidateScore;

                    if (currentScore > bestScore)
                    {
                        bestScore = currentScore;
                        best = new List<Line>(current);
                    }
                }
            }
        }

        log?.Invoke($"  annealing: {iterations} networks tested in {watch.Elapsed.TotalSeconds:0.0} s -> {Describe(bestScore)}");

        Evaluation final = Evaluate(best, widen: true);

        if (final.Score < bestScore)
        {
            final = Evaluate(best, widen: false);
        }

        return BuildResult(final, best.Count);
    }

    private static string Describe(long score)
    {
        long missing = score < 0 ? (-score + GatePenalty - 1) / GatePenalty : 0;
        long stalls = score + missing * GatePenalty;
        return missing > 0 ? $"{stalls} stalls, {missing} opening(s) not connected" : $"{stalls} stalls (score)";
    }

    private long Score(List<Line> lines)
    {
        string key = string.Join(";", lines.OrderBy(l => l.Frame).ThenBy(l => l.Ka).ThenBy(l => l.Lane).Select(l => $"{l.Frame},{l.Ka},{l.Lane}"));

        if (scoreCache.TryGetValue(key, out long cached))
        {
            return cached;
        }

        long score = Evaluate(lines, widen: false).Score;

        if (scoreCache.Count > 200_000)
        {
            scoreCache.Clear();
        }

        scoreCache[key] = score;
        return score;
    }

    private List<Line> Mutate(List<Line> lines)
    {
        List<Line> result = new List<Line>(lines);
        double r = random.NextDouble();

        if (result.Count == 0 || r < 0.15)
        {
            result.Add(RandomCandidate());
            return result;
        }

        int index = random.Next(result.Count);
        Line line = result[index];

        if (r < 0.60)
        {
            int[] shifts = { 1, 2, 5, 10, 20, 40 };
            int shift = shifts[random.Next(shifts.Length)] * (random.Next(2) == 0 ? -1 : 1);
            int ka = Math.Clamp(line.Ka + shift, 0, Math.Max(0, frames[line.Frame].Field.K - laneSteps[line.Lane]));
            result[index] = line with { Ka = ka };
        }
        else if (r < 0.75)
        {
            if (result.Count > 1)
            {
                result.RemoveAt(index);
            }
        }
        else if (r < 0.87)
        {
            result[index] = line with { Lane = random.Next(lanes.Count) };
        }
        else
        {
            result[index] = RandomCandidate();
        }

        return result;
    }

    private Line RandomCandidate()
    {
        if (pool.Count > 0 && random.NextDouble() < 0.7)
        {
            return pool[random.Next(pool.Count)];
        }

        int f = random.Next(frames.Count);
        int lane = random.Next(lanes.Count);
        int ka = random.Next(Math.Max(1, frames[f].Field.K - laneSteps[lane]));
        return new Line(f, ka, lane);
    }

    // ================================================================== candidates

    private int FrameFor(double angle)
    {
        double a = angle % Math.PI;

        if (a < 0)
        {
            a += Math.PI;
        }

        for (int i = 0; i < frames.Count; i++)
        {
            double d = Math.Abs(frames[i].Angle - a);

            if (d < 1e-3 || Math.Abs(d - Math.PI) < 1e-3)
            {
                return i;
            }
        }

        frames.Add(new Frame(a, boundary, worldObstacles));
        return frames.Count - 1;
    }

    private void BuildPool()
    {
        int defaultLane = 0;
        int count = boundary.Vertices.Count;

        // aisles behind one row of stalls along every wall
        for (int i = 0; i < count; i++)
        {
            Vec2 p = boundary.Vertices[i];
            Vec2 q = boundary.Vertices[(i + 1) % count];

            if (Vec2.Distance(p, q) < 6.0)
            {
                continue;
            }

            int f = FrameFor(Math.Atan2(q.Y - p.Y, q.X - p.X));
            Frame frame = frames[f];
            Vec2 mid = new Vec2((p.X + q.X) / 2.0, (p.Y + q.Y) / 2.0);
            Vec2 normal = boundary.InwardNormal(i, mid);
            Vec2 localMid = frame.Local.ToLocal(mid);
            Vec2 localNormal = frame.RotateToLocal(normal);

            foreach (int lane in Enumerable.Range(0, lanes.Count))
            {
                int ka = localNormal.Y > 0
                    ? (int)Math.Ceiling((localMid.Y + ParkingParameters.StallDepth - frame.Field.Y0) / Step - 1e-6)
                    : (int)Math.Floor((localMid.Y - ParkingParameters.StallDepth - lanes[lane].AisleWidth - frame.Field.Y0) / Step + 1e-6);

                AddToPool(new Line(f, ka, lane));
            }
        }

        // lines through every opening, along its inward normal
        foreach (Opening opening in input.Openings)
        {
            int f = FrameFor(Math.Atan2(opening.InwardNormal.Y, opening.InwardNormal.X));
            Frame frame = frames[f];
            Vec2 local = frame.Local.ToLocal(opening.Center);
            int ka = (int)Math.Round((local.Y - frame.Field.Y0) / Step - laneSteps[defaultLane] / 2.0);
            AddToPool(new Line(f, ka, defaultLane));
        }

        // comb lines in the dominant directions and their perpendiculars
        foreach (double angle in input.Angles.Take(4))
        {
            int f = FrameFor(angle);
            int module = 2 * nD + laneSteps[defaultLane];

            for (int ka = nD; ka <= frames[f].Field.K - laneSteps[defaultLane]; ka += module)
            {
                AddToPool(new Line(f, ka, defaultLane));
            }
        }
    }

    private void AddToPool(Line line)
    {
        if (line.Ka < 0 || line.Ka > frames[line.Frame].Field.K - laneSteps[line.Lane])
        {
            return;
        }

        if (!pool.Contains(line))
        {
            pool.Add(line);
        }
    }

    private List<List<Line>> InitialNetworks()
    {
        List<List<Line>> starts = new List<List<Line>>();
        List<Line> wall = pool.Where(l => l.Lane == 0).ToList();
        List<Line> gateLines = new List<Line>();

        foreach (Opening opening in input.Openings)
        {
            int f = FrameFor(Math.Atan2(opening.InwardNormal.Y, opening.InwardNormal.X));
            Vec2 local = frames[f].Local.ToLocal(opening.Center);
            int ka = (int)Math.Round((local.Y - frames[f].Field.Y0) / Step - laneSteps[0] / 2.0);
            gateLines.Add(new Line(f, Math.Max(0, ka), 0));
        }

        foreach (double angle in input.Angles.Take(4))
        {
            int f = FrameFor(angle);
            int fp = FrameFor(angle + Math.PI / 2.0);
            int module = 2 * nD + laneSteps[0];

            foreach (int offset in new[] { 0, module / 4, module / 2, 3 * module / 4 })
            {
                List<Line> comb = new List<Line>();

                for (int ka = nD + offset; ka <= frames[f].Field.K - laneSteps[0]; ka += module)
                {
                    comb.Add(new Line(f, ka, 0));
                }

                if (comb.Count == 0)
                {
                    continue;
                }

                starts.Add(new List<Line>(comb));

                List<Line> withCross = new List<Line>(comb);
                int kp = frames[fp].Field.K;
                withCross.Add(new Line(fp, Math.Max(0, kp / 2 - laneSteps[0] / 2), 0));
                starts.Add(withCross);

                List<Line> withGates = new List<Line>(comb);
                withGates.AddRange(gateLines);
                starts.Add(withGates);
            }
        }

        if (gateLines.Count > 0)
        {
            starts.Add(new List<Line>(gateLines));
        }

        if (wall.Count > 0)
        {
            starts.Add(new List<Line>(wall));
            List<Line> ringAndGates = new List<Line>(wall);
            ringAndGates.AddRange(gateLines);
            starts.Add(ringAndGates);
        }

        return starts;
    }

    // ================================================================== evaluation

    private Evaluation Evaluate(List<Line> lines, bool widen)
    {
        List<Piece> pieces = new List<Piece>();

        foreach (Line line in lines.Distinct())
        {
            Frame frame = frames[line.Frame];
            int nS = laneSteps[line.Lane];

            foreach (Interval iv in frame.AisleFree(line.Ka, nS, this))
            {
                pieces.Add(new Piece(line, frame, iv.Low, iv.High, frame.Field.Y(line.Ka), frame.Field.Y(line.Ka + nS)));
            }
        }

        int n = pieces.Count;
        List<int>[] neighbours = new List<int>[n];

        for (int i = 0; i < n; i++)
        {
            neighbours[i] = new List<int>();
        }

        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                if (pieces[i].Line.Frame == pieces[j].Line.Frame && pieces[i].Line == pieces[j].Line)
                {
                    continue;
                }

                if (pieces[i].WorldBox.Overlaps(pieces[j].WorldBox) && Outline.ConvexOverlap(pieces[i].Quad, pieces[j].Quad))
                {
                    neighbours[i].Add(j);
                    neighbours[j].Add(i);
                }
            }
        }

        List<Access> accesses = new List<Access>();

        foreach (Opening opening in input.Openings)
        {
            accesses.Add(FindAccess(opening, pieces));
        }

        // components
        int[] component = Enumerable.Repeat(-1, n).ToArray();
        int components = 0;

        for (int i = 0; i < n; i++)
        {
            if (component[i] >= 0)
            {
                continue;
            }

            Stack<int> stack = new Stack<int>();
            stack.Push(i);
            component[i] = components;

            while (stack.Count > 0)
            {
                int c = stack.Pop();

                foreach (int j in neighbours[c])
                {
                    if (component[j] < 0)
                    {
                        component[j] = components;
                        stack.Push(j);
                    }
                }
            }

            components++;
        }

        int bestComponent = -1;
        int bestGates = -1;
        double bestLength = -1.0;

        for (int c = 0; c < components; c++)
        {
            int gatesHere = accesses.Count(a => a.Piece >= 0 && component[a.Piece] == c);
            double length = pieces.Where((p, i) => component[i] == c).Sum(p => p.X1 - p.X0);

            if (gatesHere > bestGates || (gatesHere == bestGates && length > bestLength))
            {
                bestComponent = c;
                bestGates = gatesHere;
                bestLength = length;
            }
        }

        bool[] alive = new bool[n];

        for (int i = 0; i < n; i++)
        {
            alive[i] = component[i] == bestComponent;
        }

        int bridges = 0;

        if (traffic == TrafficMode.OneWay && bestComponent >= 0)
        {
            HashSet<int> gatePieces = accesses.Where(a => a.Piece >= 0).Select(a => a.Piece).ToHashSet();
            bool changed = true;

            while (changed)
            {
                changed = false;

                for (int i = 0; i < n; i++)
                {
                    if (alive[i] && !gatePieces.Contains(i) && neighbours[i].Count(j => alive[j]) <= 1)
                    {
                        alive[i] = false;
                        changed = true;
                    }
                }
            }

            bridges = CountBridges(neighbours, alive);
        }

        int connectedGates = accesses.Count(a => a.Piece >= 0 && alive[a.Piece]);

        // stalls
        List<Quad> blockers = new List<Quad>();

        for (int i = 0; i < n; i++)
        {
            if (alive[i])
            {
                blockers.Add(new Quad(pieces[i].Quad, i));
            }
        }

        foreach (Access a in accesses)
        {
            if (a.Piece >= 0 && alive[a.Piece] && a.Quad is not null)
            {
                blockers.Add(new Quad(a.Quad, -1));
            }
        }

        List<Quad> placed = new List<Quad>();
        List<RowResult> rows = new List<RowResult>();
        int stalls = 0;

        foreach (int i in Enumerable.Range(0, n).Where(i => alive[i]).OrderByDescending(i => pieces[i].X1 - pieces[i].X0))
        {
            foreach (bool above in new[] { true, false })
            {
                RowResult? row = PlaceRow(pieces[i], i, above, blockers, placed, neighbours[i], pieces, widen);

                if (row is not null)
                {
                    rows.Add(row);
                    stalls += row.Stalls.Count;
                }
            }
        }

        long score = stalls - GatePenalty * (input.Openings.Count - connectedGates) - (long)BridgePenalty * bridges;

        return new Evaluation(score, stalls, pieces, alive, neighbours, accesses, rows);
    }

    private RowResult? PlaceRow(Piece piece, int index, bool above, List<Quad> blockers, List<Quad> placed, List<int> junctions, List<Piece> pieces, bool widen)
    {
        Frame frame = piece.Frame;
        int nS = laneSteps[piece.Line.Lane];
        int i = above ? piece.Line.Ka + nS : piece.Line.Ka - nD;

        if (i < 0 || i + nD > frame.Field.K)
        {
            return null;
        }

        double y0 = frame.Field.Y(i);
        double y1 = frame.Field.Y(i + nD);
        double zone0 = above ? y0 : frame.Field.Y(i + nD - nR);
        double zone1 = above ? frame.Field.Y(i + nR) : y1;

        List<Interval> blocks = new List<Interval>();

        foreach (Quad q in blockers)
        {
            if (q.Owner == index)
            {
                continue;
            }

            IReadOnlyList<Vec2> local = frame.ToLocal(q.Points);
            Interval? full = XRange(local, y0, y1);

            if (full is not null)
            {
                blocks.Add(full.Value);
            }

            bool junction = q.Owner < 0 || junctions.Contains(q.Owner);

            if (junction)
            {
                Interval? zone = XRange(local, zone0, zone1);

                if (zone is not null)
                {
                    blocks.Add(new Interval(zone.Value.Low - Radius, zone.Value.High + Radius));
                }
            }
        }

        foreach (Quad q in placed)
        {
            Interval? r = XRange(frame.ToLocal(q.Points), y0 + 0.01, y1 - 0.01);

            if (r is not null)
            {
                blocks.Add(r.Value);
            }
        }

        int minIndex = laneMinWidthIndex[piece.Line.Lane];
        double minWidth = tableWidths[minIndex];
        IReadOnlyList<Interval> Free(int widthIndex) =>
            IntervalSet.Subtract(
                IntervalSet.Intersect(frame.RowFree(i, above, tableWidths[widthIndex], this), new[] { new Interval(piece.X0, piece.X1) }),
                blocks);

        IReadOnlyList<Interval> free = Free(minIndex);
        int target = Count(free, minWidth);

        if (target == 0)
        {
            return null;
        }

        double width = minWidth;

        if (widen)
        {
            for (int w = minIndex + 1; w < tableWidths.Length; w++)
            {
                IReadOnlyList<Interval> candidate = Free(w);

                if (Count(candidate, tableWidths[w]) < target)
                {
                    break;
                }

                width = tableWidths[w];
                free = candidate;
            }
        }

        List<BoundingBox> stalls = new List<BoundingBox>();

        foreach (Interval iv in free)
        {
            int count = (int)Math.Floor(iv.Length / width + CountTolerance);

            if (count <= 0)
            {
                continue;
            }

            for (int j = 0; j < count; j++)
            {
                stalls.Add(new BoundingBox(iv.Low + j * width, y0, iv.Low + (j + 1) * width, y1));
            }

            placed.Add(new Quad(frame.ToWorld(new BoundingBox(iv.Low, y0, iv.Low + count * width, y1).Corners), -2));
        }

        return new RowResult(frame, index, width, stalls);
    }

    private static int Count(IReadOnlyList<Interval> free, double width)
    {
        int n = 0;

        foreach (Interval iv in free)
        {
            n += (int)Math.Floor(iv.Length / width + CountTolerance);
        }

        return n;
    }

    private Access FindAccess(Opening opening, List<Piece> pieces)
    {
        double hw = opening.AccessWidth / 2.0;
        Vec2 c = opening.Center;
        Vec2 d = opening.InwardNormal;
        int bestPiece = -1;
        double bestT = double.MaxValue;

        for (int i = 0; i < pieces.Count; i++)
        {
            Piece p = pieces[i];
            Vec2 lc = p.Frame.Local.ToLocal(c);
            Vec2 ld = p.Frame.RotateToLocal(d);
            double? t = RayEntry(lc, ld, new BoundingBox(p.X0 + hw, p.Y0, p.X1 - hw, p.Y1));

            if (t is not null && t.Value < bestT && t.Value < 200.0)
            {
                bestT = t.Value;
                bestPiece = i;
            }
        }

        if (bestPiece < 0)
        {
            return new Access(-1, null);
        }

        if (bestT <= 0.0)
        {
            return new Access(bestPiece, null);
        }

        Piece hit = pieces[bestPiece];
        double depth = Math.Min(MinPass, hit.Y1 - hit.Y0);
        double length = bestT + depth;
        Vec2 side = new Vec2(-d.Y * hw, d.X * hw);
        Vec2[] quad =
        {
            new Vec2(c.X - side.X, c.Y - side.Y),
            new Vec2(c.X + side.X, c.Y + side.Y),
            new Vec2(c.X + side.X + d.X * length, c.Y + side.Y + d.Y * length),
            new Vec2(c.X - side.X + d.X * length, c.Y - side.Y + d.Y * length)
        };

        foreach (Obstacle o in input.Obstacles)
        {
            if (BoundingBox.Of(quad).Overlaps(o.Box) && Outline.ConvexOverlap(quad, o.Points))
            {
                return new Access(-1, null);
            }
        }

        return new Access(bestPiece, quad);
    }

    /// <summary>Entry parameter of the ray into an axis-aligned box (negative when the origin is inside), or null.</summary>
    private static double? RayEntry(Vec2 o, Vec2 d, BoundingBox box)
    {
        if (box.MaxX <= box.MinX)
        {
            return null;
        }

        double tMin = double.MinValue;
        double tMax = double.MaxValue;

        if (Math.Abs(d.X) < 1e-12)
        {
            if (o.X < box.MinX || o.X > box.MaxX)
            {
                return null;
            }
        }
        else
        {
            double t1 = (box.MinX - o.X) / d.X;
            double t2 = (box.MaxX - o.X) / d.X;
            tMin = Math.Max(tMin, Math.Min(t1, t2));
            tMax = Math.Min(tMax, Math.Max(t1, t2));
        }

        if (Math.Abs(d.Y) < 1e-12)
        {
            if (o.Y < box.MinY || o.Y > box.MaxY)
            {
                return null;
            }
        }
        else
        {
            double t1 = (box.MinY - o.Y) / d.Y;
            double t2 = (box.MaxY - o.Y) / d.Y;
            tMin = Math.Max(tMin, Math.Min(t1, t2));
            tMax = Math.Min(tMax, Math.Max(t1, t2));
        }

        if (tMax < tMin || tMax < 0.0)
        {
            return null;
        }

        return tMin;
    }

    private static int CountBridges(List<int>[] neighbours, bool[] alive)
    {
        int bridges = 0;
        int n = neighbours.Length;

        for (int i = 0; i < n; i++)
        {
            if (!alive[i])
            {
                continue;
            }

            foreach (int j in neighbours[i])
            {
                if (j <= i || !alive[j])
                {
                    continue;
                }

                HashSet<int> seen = new HashSet<int> { i };
                Stack<int> stack = new Stack<int>();
                stack.Push(i);
                bool reached = false;

                while (stack.Count > 0 && !reached)
                {
                    int c = stack.Pop();

                    foreach (int k in neighbours[c])
                    {
                        if (!alive[k] || seen.Contains(k) || (c == i && k == j))
                        {
                            continue;
                        }

                        if (k == j)
                        {
                            reached = true;
                            break;
                        }

                        seen.Add(k);
                        stack.Push(k);
                    }
                }

                if (!reached)
                {
                    bridges++;
                }
            }
        }

        return bridges;
    }

    internal static Interval? XRange(IReadOnlyList<Vec2> points, double ya, double yb)
    {
        double minY = double.MaxValue, maxY = double.MinValue;

        foreach (Vec2 p in points)
        {
            minY = Math.Min(minY, p.Y);
            maxY = Math.Max(maxY, p.Y);
        }

        if (minY >= yb || maxY <= ya)
        {
            return null;
        }

        return new Obstacle(ObstacleKind.Spine, points).XRange(ya, yb);
    }

    // ================================================================== result

    private ParkingLayoutResult BuildResult(Evaluation e, int lineCount)
    {
        List<LayoutRect> stalls = new List<LayoutRect>();

        foreach (RowResult row in e.Rows)
        {
            foreach (BoundingBox s in row.Stalls)
            {
                IReadOnlyList<Vec2> c = row.Frame.ToWorld(s.Corners);
                stalls.Add(new LayoutRect(c[0], c[1], c[2], c[3]));
            }
        }

        List<LayoutRect> aisles = new List<LayoutRect>();

        for (int i = 0; i < e.Pieces.Count; i++)
        {
            if (!e.Alive[i])
            {
                continue;
            }

            Piece p = e.Pieces[i];
            (double lo, double hi) = TrimmedExtent(e, i);

            if (hi - lo < 0.5)
            {
                continue;
            }

            IReadOnlyList<Vec2> c = p.Frame.ToWorld(new BoundingBox(lo, p.Y0, hi, p.Y1).Corners);
            aisles.Add(new LayoutRect(c[0], c[1], c[2], c[3]));
        }

        List<OpeningResult> openings = new List<OpeningResult>();

        for (int g = 0; g < input.Openings.Count; g++)
        {
            Access a = e.Accesses[g];
            bool connected = a.Piece >= 0 && e.Alive[a.Piece];
            LayoutRect? access = a.Quad is null ? null : new LayoutRect(a.Quad[0], a.Quad[1], a.Quad[2], a.Quad[3]);

            if (connected && access is not null)
            {
                aisles.Add(access);
            }

            openings.Add(new OpeningResult(input.Openings[g], access, connected));
        }

        return new ParkingLayoutResult(
            frames.Count > 0 ? frames[0].Angle : 0.0,
            traffic,
            stalls,
            Array.Empty<LayoutRect>(),
            Array.Empty<IReadOnlyList<Vec2>>(),
            aisles,
            openings,
            lineCount,
            0);
    }

    /// <summary>Piece extent reduced to its stalls, junctions and accesses (dead ends without stalls are cut).</summary>
    private (double Low, double High) TrimmedExtent(Evaluation e, int index)
    {
        Piece p = e.Pieces[index];
        double lo = double.MaxValue;
        double hi = double.MinValue;

        foreach (RowResult row in e.Rows.Where(r => r.Piece == index))
        {
            foreach (BoundingBox s in row.Stalls)
            {
                lo = Math.Min(lo, s.MinX);
                hi = Math.Max(hi, s.MaxX);
            }
        }

        List<IReadOnlyList<Vec2>> touching = new List<IReadOnlyList<Vec2>>();

        foreach (int j in e.Neighbours[index])
        {
            if (e.Alive[j])
            {
                touching.Add(e.Pieces[j].Quad);
            }
        }

        foreach (Access a in e.Accesses)
        {
            if (a.Piece == index)
            {
                touching.Add(a.Quad ?? (IReadOnlyList<Vec2>)new BoundingBox(p.X0, p.Y0, p.X1, p.Y1).Corners.Select(p.Frame.Local.ToWorld).ToList());
            }
        }

        foreach (IReadOnlyList<Vec2> q in touching)
        {
            Interval? r = XRange(p.Frame.ToLocal(q), p.Y0, p.Y1);

            if (r is not null)
            {
                lo = Math.Min(lo, Math.Max(p.X0, r.Value.Low));
                hi = Math.Max(hi, Math.Min(p.X1, r.Value.High));
            }
        }

        if (lo > hi)
        {
            return (0.0, 0.0);
        }

        return (Math.Max(p.X0, lo), Math.Min(p.X1, hi));
    }

    // ================================================================== obstacle rules (PKMAX)

    internal void AddBlocks(List<Interval> blocks, List<Obstacle> obstacles, double ya, double yb, Func<ObstacleKind, (double Dy, double Dx)?> rule)
    {
        foreach (Obstacle o in obstacles)
        {
            (double Dy, double Dx)? r = rule(o.Kind);

            if (r is null)
            {
                continue;
            }

            double lo = ya - r.Value.Dy;
            double hi = yb + r.Value.Dy;

            if (o.Box.MinY >= hi || o.Box.MaxY <= lo)
            {
                continue;
            }

            Interval? xr = o.XRange(lo, hi);

            if (xr is not null)
            {
                blocks.Add(new Interval(xr.Value.Low - r.Value.Dx, xr.Value.High + r.Value.Dx));
            }
        }
    }

    internal static (double, double)? RearRule(ObstacleKind kind) => kind switch
    {
        ObstacleKind.Core => (0.5, 0.5),
        _ => (0.0, 0.0)
    };

    internal static (double, double)? NearRule(ObstacleKind kind, double e) => kind switch
    {
        ObstacleKind.Core => (0.5, 0.5 + e),
        ObstacleKind.Mamad => (0.0, e),
        ObstacleKind.Column => (0.0, e),
        _ => (0.0, 0.0)
    };

    internal (double, double)? AisleRule(ObstacleKind kind) => kind switch
    {
        ObstacleKind.Core => (0.5, 0.5),
        ObstacleKind.Mamad => (0.5, 0.5),
        ObstacleKind.Column => (columnClearance, minimumWallOffset + 0.01),
        _ => null
    };

    internal int RearSteps => n12;

    internal int NearSteps => nNear;

    // ================================================================== types

    internal readonly record struct Line(int Frame, int Ka, int Lane);

    private sealed record Quad(IReadOnlyList<Vec2> Points, int Owner);

    private sealed record Access(int Piece, Vec2[]? Quad);

    private sealed record RowResult(Frame Frame, int Piece, double Width, List<BoundingBox> Stalls);

    private sealed record Evaluation(
        long Score,
        int Stalls,
        List<Piece> Pieces,
        bool[] Alive,
        List<int>[] Neighbours,
        List<Access> Accesses,
        List<RowResult> Rows);

    private sealed class Piece
    {
        public Piece(Line line, Frame frame, double x0, double x1, double y0, double y1)
        {
            Line = line;
            Frame = frame;
            X0 = x0;
            X1 = x1;
            Y0 = y0;
            Y1 = y1;
            Quad = frame.ToWorld(new BoundingBox(x0, y0, x1, y1).Corners);
            WorldBox = BoundingBox.Of(Quad);
        }

        public Line Line { get; }

        public Frame Frame { get; }

        public double X0 { get; }

        public double X1 { get; }

        public double Y0 { get; }

        public double Y1 { get; }

        public IReadOnlyList<Vec2> Quad { get; }

        public BoundingBox WorldBox { get; }
    }

    internal sealed class Frame
    {
        private readonly Dictionary<(int, int), IReadOnlyList<Interval>> aisleCache = new Dictionary<(int, int), IReadOnlyList<Interval>>();
        private readonly Dictionary<(int, bool, double), IReadOnlyList<Interval>> rowCache = new Dictionary<(int, bool, double), IReadOnlyList<Interval>>();
        private readonly double cos;
        private readonly double sin;

        public Frame(double angle, Polygon2 boundary, List<Obstacle> worldObstacles)
        {
            Angle = angle;
            Local = new LocalFrame(boundary.Vertices[0], angle);
            Field = new StripField(new Polygon2(boundary.Vertices.Select(Local.ToLocal)), Step);
            Obstacles = worldObstacles.Select(o => o.Transform(Local.ToLocal)).ToList();
            cos = Math.Cos(angle);
            sin = Math.Sin(angle);
        }

        public double Angle { get; }

        public LocalFrame Local { get; }

        public StripField Field { get; }

        public List<Obstacle> Obstacles { get; }

        public Vec2 RotateToLocal(Vec2 v) => new Vec2(v.X * cos + v.Y * sin, v.Y * cos - v.X * sin);

        public IReadOnlyList<Vec2> ToLocal(IReadOnlyList<Vec2> points) => points.Select(Local.ToLocal).ToList();

        public IReadOnlyList<Vec2> ToWorld(IReadOnlyList<Vec2> points) => points.Select(Local.ToWorld).ToList();

        public IReadOnlyList<Interval> AisleFree(int ka, int nS, NetworkSearch owner)
        {
            if (aisleCache.TryGetValue((ka, nS), out IReadOnlyList<Interval>? cached))
            {
                return cached;
            }

            IReadOnlyList<Interval> free = Field.Free(ka, ka + nS);

            if (free.Count > 0)
            {
                List<Interval> blocks = new List<Interval>();
                owner.AddBlocks(blocks, Obstacles, Field.Y(ka), Field.Y(ka + nS), owner.AisleRule);
                free = IntervalSet.Subtract(free, blocks).Where(iv => iv.Length >= MinPass).ToList();
            }

            aisleCache[(ka, nS)] = free;
            return free;
        }

        /// <summary>Free x-intervals of a stall row (boundary and obstacles only).</summary>
        public IReadOnlyList<Interval> RowFree(int i, bool aisleBelow, double stallWidth, NetworkSearch owner)
        {
            if (rowCache.TryGetValue((i, aisleBelow, stallWidth), out IReadOnlyList<Interval>? cached))
            {
                return cached;
            }

            double e = ParkingParameters.WallOffsetFor(stallWidth);
            int n12 = owner.RearSteps;
            int nNear = owner.NearSteps;
            int kr = aisleBelow ? i + nNear : i;
            int kn = aisleBelow ? i : i + n12;

            IReadOnlyList<Interval> free = IntervalSet.Intersect(
                Field.Free(kr, kr + n12),
                IntervalSet.Shrink(Field.Free(kn, kn + nNear), e));

            if (free.Count > 0)
            {
                List<Interval> blocks = new List<Interval>();
                owner.AddBlocks(blocks, Obstacles, Field.Y(kr), Field.Y(kr + n12), RearRule);
                owner.AddBlocks(blocks, Obstacles, Field.Y(kn), Field.Y(kn + nNear), k => NearRule(k, e));
                free = IntervalSet.Subtract(free, blocks);
            }

            rowCache[(i, aisleBelow, stallWidth)] = free;
            return free;
        }
    }
}
