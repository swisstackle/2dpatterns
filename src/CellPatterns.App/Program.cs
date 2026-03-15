using System;
using System.Collections.Generic;
using CellPatterns.Core;
using CellPatterns.Core.Algorithms;

// -----------------------------------------------------------------------
// Console demo: visualises initial and final grids for both algorithms.
// -----------------------------------------------------------------------

var legend = new Dictionary<int, char>
{
    [0] = 'X',  // CantBeMoved obstacle
    [1] = 'A',
    [2] = 'B',
};

RunDemo("DecentralizedGreedy", RunDecentralized);
Console.WriteLine();
RunDemo("CentralizedAssignment", RunCentralized);

static void RunDemo(string name, Func<Grid, Dictionary<int, List<Pos>>, bool> runAlgo)
{
    Console.WriteLine($"=== {name} ===");

    var grid = new Grid(10, 10);
    var (_, targetsByValue) = BuildScenario(grid);

    var legend = new Dictionary<int, char>
    {
        [0] = 'X',
        [1] = 'A',
        [2] = 'B',
    };

    Console.WriteLine("Initial grid:");
    Console.Write(grid.Render(legend));

    bool success = runAlgo(grid, targetsByValue);

    Console.WriteLine($"\nFinal grid (success={success}):");
    Console.Write(grid.Render(legend));
}

static bool RunDecentralized(Grid grid, Dictionary<int, List<Pos>> targetsByValue)
{
    var cfg = new DecentralizedGreedyConfig { MaxTicks = 2000, RandomSeed = 42 };
    return DecentralizedGreedy.Run(grid, targetsByValue, cfg);
}

static bool RunCentralized(Grid grid, Dictionary<int, List<Pos>> targetsByValue)
{
    var cfg = new CentralizedAssignmentConfig { MaxTicks = 2000, RandomSeed = 42 };
    return CentralizedAssignment.Run(grid, targetsByValue, cfg);
}

static (List<Cell> cells, Dictionary<int, List<Pos>> targetsByValue) BuildScenario(Grid grid)
{
    var cells = new List<Cell>
    {
        new Cell("c1a", 1, new Pos(0, 0)),
        new Cell("c1b", 1, new Pos(1, 0)),
        new Cell("c1c", 1, new Pos(2, 0)),
        new Cell("c2a", 2, new Pos(0, 1)),
        new Cell("c2b", 2, new Pos(1, 1)),
        new Cell("c2c", 2, new Pos(0, 2)),
    };

    var obstacle = new Cell("obs", 0, new Pos(4, 4), cantBeMoved: true);

    foreach (var c in cells) grid.Place(c);
    grid.Place(obstacle);

    var targetsByValue = new Dictionary<int, List<Pos>>
    {
        [1] = new List<Pos> { new Pos(5, 7), new Pos(6, 7), new Pos(5, 8) },
        [2] = new List<Pos> { new Pos(6, 8), new Pos(7, 7), new Pos(7, 8) },
    };

    return (cells, targetsByValue);
}
