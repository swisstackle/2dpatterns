using System.Collections.Generic;
using CellPatterns.Core;
using CellPatterns.Core.Algorithms;
using Xunit;

namespace CellPatterns.Tests
{
    /// <summary>
    /// Tests-first: These tests were written before the implementation.
    ///
    /// Scenario
    /// --------
    /// 10x10 grid.  Cells of two values (1 and 2) start as a compact cluster
    /// near the bottom-left corner.  A CantBeMoved obstacle sits between the
    /// cluster and the target region to exercise the connectivity constraint.
    /// Targets are near the top-centre of the grid.
    /// Both algorithms are tested independently (different Grid instances).
    /// Seeds are fixed so that runs are fully deterministic.
    /// </summary>
    public class PatternTests
    {
        // ------------------------------------------------------------------ helpers

        /// <summary>
        /// Builds the shared test scenario and places cells + obstacle on the
        /// supplied <paramref name="grid"/>.
        /// Returns (cells, targetsByValue).
        ///
        /// Starting layout — an "L + bottom row" shape that has concave angles allowing
        /// connectivity-preserving outward moves (unlike a compact rectangle which cannot move):
        ///
        ///   (0,2)
        ///   (0,1)(1,1)
        ///   (0,0)(1,0)(2,0)
        ///
        /// The 6 cells form a connected cluster with enough topology flexibility to navigate
        /// toward the target region while always staying in one 4-connected component.
        /// </summary>
        private static (List<Cell> cells, Dictionary<int, List<Pos>> targetsByValue)
            BuildScenario(Grid grid)
        {
            // --- Cells (L + bottom-row cluster near bottom-left) ---
            //   value 1 cells: bottom row  (0,0), (1,0), (2,0)
            //   value 2 cells: left column + corner  (0,1), (1,1), (0,2)
            var cells = new List<Cell>
            {
                new Cell("c1a", 1, new Pos(0, 0)),
                new Cell("c1b", 1, new Pos(1, 0)),
                new Cell("c1c", 1, new Pos(2, 0)),
                new Cell("c2a", 2, new Pos(0, 1)),
                new Cell("c2b", 2, new Pos(1, 1)),
                new Cell("c2c", 2, new Pos(0, 2)),
            };

            // --- CantBeMoved obstacle in the middle area ---
            // Placed at (4,4) — partly in the path between cluster and targets,
            // exercises obstacle-avoidance without completely blocking any column.
            var obstacle = new Cell("obs", 0, new Pos(4, 4), cantBeMoved: true);

            foreach (var c in cells) grid.Place(c);
            grid.Place(obstacle);

            // --- Targets near top-right ---
            //   value 1 → (5,7), (6,7), (5,8)
            //   value 2 → (6,8), (7,7), (7,8)
            var targetsByValue = new Dictionary<int, List<Pos>>
            {
                [1] = new List<Pos> { new Pos(5, 7), new Pos(6, 7), new Pos(5, 8) },
                [2] = new List<Pos> { new Pos(6, 8), new Pos(7, 7), new Pos(7, 8) },
            };

            return (cells, targetsByValue);
        }

        // ------------------------------------------------------------------ tests

        [Fact]
        public void DecentralizedGreedy_ReachesSimplePattern()
        {
            var grid = new Grid(10, 10);
            var (_, targetsByValue) = BuildScenario(grid);

            var cfg = new DecentralizedGreedyConfig
            {
                MaxTicks = 2000,
                RandomSeed = 42
            };

            bool reached = DecentralizedGreedy.Run(grid, targetsByValue, cfg);

            Assert.True(reached, "DecentralizedGreedy did not reach the target pattern within MaxTicks.");
        }

        [Fact]
        public void CentralizedAssignment_ReachesSimplePattern()
        {
            var grid = new Grid(10, 10);
            var (_, targetsByValue) = BuildScenario(grid);

            var cfg = new CentralizedAssignmentConfig
            {
                MaxTicks = 2000,
                RandomSeed = 42
            };

            bool reached = CentralizedAssignment.Run(grid, targetsByValue, cfg);

            Assert.True(reached, "CentralizedAssignment did not reach the target pattern within MaxTicks.");
        }
    }
}
