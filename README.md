# ParkingOptimizer

AutoCAD / Civil 3D plugin (C#) that lays out the maximum number of
parking stalls inside a boundary polygon according to the Israeli
Ministry of Transport parking design guidelines (2000).

It replaces the AutoLISP prototype `legacy/PKMAX.lsp`, which is kept
in the repository as the functional reference for the port.

## Structure

| Project | Target | Purpose |
|---|---|---|
| `src/ParkingOptimizer.Core` | net8.0 | Standards, geometry and the layout engine. No Autodesk references, fully unit-tested. |
| `src/ParkingOptimizer.Plugin` | net10.0-windows | AutoCAD commands (`PK_OPT`), selection, prompts and drawing. |
| `tests/ParkingOptimizer.Tests` | net8.0 | xUnit tests for Core. |
| `bundle/ParkingOptimizer.bundle` | | Autoloader bundle. |

## Build and test

```powershell
dotnet build .\ParkingOptimizer.sln
dotnet test .\ParkingOptimizer.sln
```

The Autodesk assemblies are read from
`C:\Program Files\Autodesk\AutoCAD 2025`. Override with
`-p:AutodeskInstallDir="..."` if needed.

## Porting stages

1. Skeleton: standards tables, parameters, geometry primitives, `PK_OPT` boundary and parameter report. **(current)**
2. Strip engine: free strips, obstacles (cores, MAMAD, columns), bands and the row DP.
3. Network: cross aisles, openings and access aisles, connectivity (two-way) and 2-edge-connectivity (one-way).
4. Inner radius 3.0 m, MAMAD trimming, drawing and layers.
5. Optimization improvements beyond PKMAX.
