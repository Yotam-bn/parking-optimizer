namespace ParkingOptimizer.Core.Layout;

/// <summary>
/// Runs both engines and keeps the better layout: first more connected
/// openings, then more stalls.
///   Engine 1 - rows (PKMAX port, one row direction, cross aisles).
///   Engine 2 - network search (aisles in any direction, stalls along
///              every aisle, R3.0 junction zones, simulated annealing).
/// </summary>
public static class CombinedLayoutEngine
{
    public static ParkingLayoutResult Run(ParkingInput input, Action<string>? log = null, NetworkOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(input);

        log?.Invoke("--- Engine 1: rows (PKMAX port) ---");
        ParkingLayoutResult rows = ParkingLayoutEngine.Run(input, log);
        log?.Invoke($"  engine 1 -> {rows.StallCount} stalls, openings {rows.ConnectedOpenings}/{rows.Openings.Count}");

        log?.Invoke("--- Engine 2: network search ---");
        ParkingLayoutResult network = NetworkLayoutEngine.Run(input, options, log);
        log?.Invoke($"  engine 2 -> {network.StallCount} stalls, openings {network.ConnectedOpenings}/{network.Openings.Count}");

        bool networkBetter = network.ConnectedOpenings > rows.ConnectedOpenings
            || (network.ConnectedOpenings == rows.ConnectedOpenings && network.StallCount > rows.StallCount);

        log?.Invoke($"Chosen: engine {(networkBetter ? 2 : 1)}");
        return networkBetter ? network : rows;
    }
}
