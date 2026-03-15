using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

namespace CellPatterns.Core.Algorithms
{
    public class CentralizedAssignmentConfig
    {
        public int MaxTicks { get; set; } = 2000;
        public int RandomSeed { get; set; } = 1234;
    }

    /// <summary>
    /// Centralised assignment algorithm.
    ///
    /// Phase 1 (per tick): Hungarian algorithm assigns each movable cell to a unique target
    /// position within its value-group, minimising total Manhattan distance.
    ///
    /// Phase 2 (per tick): each cell routes toward its assigned target using BFS over the
    /// current grid (treating CantBeMoved cells as walls) to find the globally-optimal
    /// next step.  Proposals are shuffled and applied sequentially; each application
    /// re-verifies that the move preserves the connectivity of the non-fixed cells.
    ///
    /// Fallback hierarchy when BFS step fails connectivity:
    ///   2. Local-greedy: best strictly-improving connectivity-preserving neighbour.
    ///   3. Sideways: same-distance connectivity-preserving neighbour.
    ///   4. Random exploration: any connectivity-preserving adjacent move (escapes
    ///      topological deadlocks that the greedy steps cannot resolve alone).
    /// </summary>
    public static class CentralizedAssignment
    {
        public static bool Run(
            Grid grid,
            Dictionary<int, List<Pos>> targetsByValue,
            CentralizedAssignmentConfig cfg,
            CancellationToken ct = default)
        {
            var rng = new Random(cfg.RandomSeed);

            for (int tick = 0; tick < cfg.MaxTicks; tick++)
            {
                ct.ThrowIfCancellationRequested();

                if (IsGoalReached(grid, targetsByValue))
                    return true;

                // Recompute assignments each tick so cells that have reached their
                // target are skipped and others can take the closest remaining one.
                var assignments = ComputeAssignments(grid, targetsByValue);

                var proposals = BuildProposals(grid, assignments, rng);

                Shuffle(proposals, rng);

                var origOccupied = grid.OccupiedPositions()
                    .Where(p => { grid.TryGet(p, out var c); return c != null && !c.CantBeMoved(); })
                    .ToList();

                var acceptedMoves = new List<(Pos from, Pos to)>();
                var movedThisTick = new HashSet<Pos>();

                foreach (var (from, to) in proposals)
                {
                    if (!grid.IsOccupied(from)) continue;
                    if (grid.TryGet(to, out var occupant) && occupant!.CantBeMoved()) continue;
                    if (grid.IsOccupied(to) && movedThisTick.Contains(to)) continue;

                    var check = new List<(Pos, Pos)>(acceptedMoves) { (from, to) };
                    if (!grid.IsConnectedAfterApplyingMoves(check, origOccupied)) continue;

                    acceptedMoves.Add((from, to));
                    movedThisTick.Add(to);
                    grid.ApplyMove(from, to);
                }
            }

            return IsGoalReached(grid, targetsByValue);
        }

        // ── goal check ──────────────────────────────────────────────────────────────

        private static bool IsGoalReached(Grid grid, Dictionary<int, List<Pos>> targetsByValue)
        {
            foreach (var (value, targets) in targetsByValue)
                foreach (var t in targets)
                    if (!grid.TryGet(t, out var c) || c!.Value != value)
                        return false;
            return true;
        }

        // ── Hungarian assignment ─────────────────────────────────────────────────────

        /// <summary>
        /// For each value group, runs the Hungarian algorithm to produce a minimum-cost
        /// one-to-one assignment of movable cells to target positions.
        /// Returns a mapping: current cell position → assigned target position.
        /// </summary>
        private static Dictionary<Pos, Pos> ComputeAssignments(
            Grid grid,
            Dictionary<int, List<Pos>> targetsByValue)
        {
            var result = new Dictionary<Pos, Pos>();

            foreach (var (value, targets) in targetsByValue)
            {
                var cells = grid.OccupiedPositions()
                    .Where(p =>
                    {
                        grid.TryGet(p, out var c);
                        return c != null && c.Value == value && !c.CantMove();
                    })
                    .ToList();

                if (cells.Count == 0 || targets.Count == 0) continue;

                int n = Math.Max(cells.Count, targets.Count);

                int[,] cost = new int[n, n];
                for (int i = 0; i < cells.Count; i++)
                    for (int j = 0; j < targets.Count; j++)
                        cost[i, j] = cells[i].Manhattan(targets[j]);

                var assignment = Hungarian(cost, n);

                for (int i = 0; i < cells.Count; i++)
                {
                    int j = assignment[i];
                    if (j < targets.Count)
                        result[cells[i]] = targets[j];
                }
            }

            return result;
        }

        /// <summary>
        /// Hungarian algorithm (O(n³)).  Returns assignment[i] = j meaning row i → column j.
        /// </summary>
        private static int[] Hungarian(int[,] cost, int n)
        {
            int[] u   = new int[n + 1];
            int[] v   = new int[n + 1];
            int[] p   = new int[n + 1]; // p[j] = row assigned to column j (1-indexed)
            int[] way = new int[n + 1];

            for (int i = 1; i <= n; i++)
            {
                p[0] = i;
                int j0 = 0;
                int[] minVal = new int[n + 1];
                bool[] used  = new bool[n + 1];
                for (int k = 0; k <= n; k++) minVal[k] = int.MaxValue;

                do
                {
                    used[j0] = true;
                    int i0 = p[j0], delta = int.MaxValue, j1 = -1;

                    for (int j = 1; j <= n; j++)
                    {
                        if (!used[j])
                        {
                            int cur = cost[i0 - 1, j - 1] - u[i0] - v[j];
                            if (cur < minVal[j]) { minVal[j] = cur; way[j] = j0; }
                            if (minVal[j] < delta) { delta = minVal[j]; j1 = j; }
                        }
                    }

                    for (int j = 0; j <= n; j++)
                        if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                        else          minVal[j] -= delta;

                    j0 = j1;
                } while (p[j0] != 0);

                do { int j1 = way[j0]; p[j0] = p[j1]; j0 = j1; } while (j0 != 0);
            }

            int[] assignment = new int[n];
            for (int j = 1; j <= n; j++)
                if (p[j] != 0) assignment[p[j] - 1] = j - 1;
            return assignment;
        }

        // ── proposal generation ──────────────────────────────────────────────────────

        private static List<(Pos from, Pos to)> BuildProposals(
            Grid grid,
            Dictionary<Pos, Pos> assignments,
            Random rng)
        {
            var proposals = new List<(Pos from, Pos to)>();

            foreach (var (cellPos, target) in assignments)
            {
                if (!grid.TryGet(cellPos, out var cell) || cell == null) continue;
                if (cell.CantMove()) continue;
                if (cellPos == target) continue;

                var move = PickBestMove(grid, cellPos, target, rng);
                if (move.HasValue)
                    proposals.Add((cellPos, move.Value));
            }

            return proposals;
        }

        /// <summary>
        /// Centralised routing uses BFS to find the globally-optimal next step toward the
        /// assigned target (routes around CantBeMoved obstacles).  Falls back to local-greedy,
        /// sideways, then random exploration when the BFS step would disconnect the cluster.
        /// </summary>
        private static Pos? PickBestMove(Grid grid, Pos pos, Pos target, Random rng)
        {
            int currentDist = pos.Manhattan(target);

            // 1. BFS-guided step (global optimal path, avoids CantBeMoved walls)
            var bfsStep = grid.FindNextStep(pos, target);
            if (bfsStep.HasValue &&
                !(grid.TryGet(bfsStep.Value, out var bfsCellAtTarget) && bfsCellAtTarget!.CantBeMoved()))
            {
                return bfsStep.Value;
            }

            // 2. Local greedy: best strictly-improving neighbour
            Pos? best = null;
            int bestDist = currentDist;
            foreach (var nb in grid.NeighborPositions(pos))
            {
                if (grid.TryGet(nb, out var nbCell) && nbCell!.CantBeMoved()) continue;
                int d = nb.Manhattan(target);
                if (d < bestDist)
                { bestDist = d; best = nb; }
            }
            if (best.HasValue) return best;

            // 3. Sideways: same-distance neighbour
            foreach (var nb in grid.NeighborPositions(pos))
            {
                if (grid.TryGet(nb, out var nbCell) && nbCell!.CantBeMoved()) continue;
                if (nb.Manhattan(target) == currentDist)
                    return nb;
            }

            // 4. Any neighbour (exploration)
            var valid = grid.NeighborPositions(pos)
                .Where(nb => !(grid.TryGet(nb, out var nc) && nc!.CantBeMoved()))
                .ToList();
            if (valid.Count > 0)
                return valid[rng.Next(valid.Count)];

            return null;
        }

        // ── helpers ─────────────────────────────────────────────────────────────────

        private static void Shuffle<T>(List<T> list, Random rng)
        {
            for (int i = list.Count - 1; i > 0; i--)
            {
                int j = rng.Next(i + 1);
                (list[i], list[j]) = (list[j], list[i]);
            }
        }
    }
}
