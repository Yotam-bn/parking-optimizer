namespace ParkingOptimizer.Core.Standards;

/// <summary>
/// Circulation mode of the parking facility.
/// Any two-way opening makes the whole facility two-way.
/// Entrances only plus exits only make it one-way.
/// </summary>
public enum TrafficMode
{
    OneWay,
    TwoWay
}
