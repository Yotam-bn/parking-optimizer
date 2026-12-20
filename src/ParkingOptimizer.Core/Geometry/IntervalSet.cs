namespace ParkingOptimizer.Core.Geometry;

/// <summary>
/// Operations on sorted, non-overlapping interval lists
/// (port of the AutoLISP pk:iv-* functions).
/// </summary>
public static class IntervalSet
{
    public const double Tolerance = 1e-6;

    public static IReadOnlyList<Interval> Intersect(IReadOnlyList<Interval> first, IReadOnlyList<Interval> second)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);

        List<Interval> result = new List<Interval>();
        int i = 0;
        int j = 0;

        while (i < first.Count && j < second.Count)
        {
            Interval a = first[i];
            Interval b = second[j];
            double low = Math.Max(a.Low, b.Low);
            double high = Math.Min(a.High, b.High);

            if (high - low > Tolerance)
            {
                result.Add(new Interval(low, high));
            }

            if (a.High < b.High)
            {
                i++;
            }
            else
            {
                j++;
            }
        }

        return result;
    }

    public static IReadOnlyList<Interval> Subtract(IReadOnlyList<Interval> source, double low, double high)
    {
        ArgumentNullException.ThrowIfNull(source);

        List<Interval> result = new List<Interval>();

        foreach (Interval interval in source)
        {
            if (high <= interval.Low || low >= interval.High)
            {
                result.Add(interval);
                continue;
            }

            if (low - interval.Low > Tolerance)
            {
                result.Add(new Interval(interval.Low, low));
            }

            if (interval.High - high > Tolerance)
            {
                result.Add(new Interval(high, interval.High));
            }
        }

        return result;
    }

    public static IReadOnlyList<Interval> Subtract(IReadOnlyList<Interval> source, IEnumerable<Interval> blocks)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(blocks);

        IReadOnlyList<Interval> current = source;

        foreach (Interval block in blocks)
        {
            if (current.Count == 0)
            {
                break;
            }

            current = Subtract(current, block.Low, block.High);
        }

        return current;
    }

    /// <summary>Shrinks every interval by <paramref name="amount"/> on both sides.</summary>
    public static IReadOnlyList<Interval> Shrink(IReadOnlyList<Interval> source, double amount)
    {
        ArgumentNullException.ThrowIfNull(source);

        List<Interval> result = new List<Interval>();

        foreach (Interval interval in source)
        {
            if (interval.Length - 2.0 * amount > Tolerance)
            {
                result.Add(new Interval(interval.Low + amount, interval.High - amount));
            }
        }

        return result;
    }

    /// <summary>True when one interval fully contains [low, high].</summary>
    public static bool Contains(IReadOnlyList<Interval> source, double low, double high)
    {
        ArgumentNullException.ThrowIfNull(source);

        foreach (Interval interval in source)
        {
            if (interval.Low <= low + Tolerance && interval.High >= high - Tolerance)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>True when any block overlaps the open range (low, high).</summary>
    public static bool Overlaps(IEnumerable<Interval> blocks, double low, double high)
    {
        ArgumentNullException.ThrowIfNull(blocks);

        foreach (Interval block in blocks)
        {
            if (block.Low < high && block.High > low)
            {
                return true;
            }
        }

        return false;
    }
}
