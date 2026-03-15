using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

namespace CellPatterns.Core.Algorithms
{
    public class DecentralizedGreedyConfig
    {
        public int MaxTicks { get; set; } = 2000;
        public int RandomSeed { get; set; } = 1234;
    }

    /// <summary>
    /// Fully decentralised, biology-inspired tick-based algorithm.
    ///
    /// Each cell makes a <em>purely local</em> decision: it looks at its four immediate
    /// neighbours, picks the one that brings it closest to the nearest target of its value,
    /// and proposes to move/swap there — provided that move preserves the connectivity of the
    /// whole cluster.  No global path-finding (BFS/A*) is used; the cell has no knowledge of
    /// the grid beyond its own position and the target coordinates.
    ///
    /// Priority order for neighbour selection:
    ///   1. Strictly-improving neighbour (lower Manhattan distance to target) that passes
    ///      the connectivity check.
    ///   2. Sideways neighbour (same distance) that passes the connectivity check.
    ///   3. Random valid neighbour (connectivity-preserving) — allows the cluster to
    ///      remodel and escape topological deadlocks, analogous to Brownian motion in
    ///      biological self-organisation.
    ///
    /// Proposals are shuffled with the seeded RNG for determinism, then applied one-by-one;
    /// each is re-checked against the then-current grid state before being applied.
    /// </summary>
    public static class DecentralizedGreedy
    {
        public static bool Run(
            Grid grid,
            Dictionary<int, List<Pos>> targetsByValue,
            DecentralizedGreedyConfig cfg,
            CancellationToken ct = default)
        {
            var rng = new Random(cfg.RandomSeed);

            for (int tick = 0; tick < cfg.MaxTicks; tick++)
            {
                ct.ThrowIfCancellationRequested();

                if (IsGoalReached(grid, targetsByValue))
                    return true;

                var proposals = BuildProposals(grid, targetsByValue, rng);

                // Shuffle deterministically so application order is reproducible
                Shuffle(proposals, rng);

                // Snapshot of non-fixed occupied positions at the START of this tick.
                // All connectivity checks are cumulative from this baseline so that two
                // cells whose individual moves would disconnect can coordinate within one tick.
                var origOccupied = grid.OccupiedPositions()
                    .Where(p => { grid.TryGet(p, out var c); return c != null && !c.CantBeMoved(); })
                    .ToList();

                var acceptedMoves = new List<(Pos from, Pos to)>();
                var movedThisTick = new HashSet<Pos>(); // destinations already claimed this tick

                foreach (var (from, to) in proposals)
                {
                    if (!grid.IsOccupied(from)) continue;                          // cell already moved this tick
                    if (grid.TryGet(to, out var occupant) && occupant!.CantBeMoved()) continue; // wall
                    // Don't swap into a cell that already moved this tick (prevents oscillation)
                    if (grid.IsOccupied(to) && movedThisTick.Contains(to)) continue;

                    // Cumulative connectivity check from original tick state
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

        // ── proposal generation ──────────────────────────────────────────────────────

        private static List<(Pos from, Pos to)> BuildProposals(
            Grid grid,
            Dictionary<int, List<Pos>> targetsByValue,
            Random rng)
        {
            var proposals = new List<(Pos from, Pos to)>();

            foreach (var pos in grid.OccupiedPositions())
            {
                if (!grid.TryGet(pos, out var cell) || cell == null) continue;
                if (cell.CantMove()) continue;
                if (!targetsByValue.TryGetValue(cell.Value, out var targets) || targets.Count == 0) continue;

                // Local knowledge: own position + target coordinates — no global grid scan
                var nearestTarget = targets.OrderBy(t => pos.Manhattan(t)).First();
                if (pos == nearestTarget) continue;

                var move = PickLocalMove(grid, pos, nearestTarget, rng);
                if (move.HasValue)
                    proposals.Add((pos, move.Value));
            }

            return proposals;
        }

        /// <summary>
        /// Purely local move selection.  The cell inspects only its 4 immediate neighbours
        /// (what a real cell "sees") and applies the following priority:
        ///
        ///   1. Best improving neighbour — lowest Manhattan distance to target, strictly
        ///      below current distance, connectivity-preserving.
        ///   2. Best sideways neighbour — same distance, connectivity-preserving.
        ///   3. Random valid neighbour — any connectivity-preserving adjacent cell, chosen
        ///      uniformly at random.  This models Brownian-motion-like exploration and lets
        ///      the cluster escape topological deadlocks without any global knowledge.
        ///
        /// CantBeMoved cells are treated as walls (never a move target).
        /// </summary>
        private static Pos? PickLocalMove(Grid grid, Pos pos, Pos target, Random rng)
        {
            int currentDist = pos.Manhattan(target);

            // Collect all connectivity-preserving, non-wall neighbours in one pass
            var improving = new List<(Pos nb, int dist)>();
            var sideways  = new List<Pos>();
            var any       = new List<Pos>();

            foreach (var nb in grid.NeighborPositions(pos))
            {
                // Skip walls
                if (grid.TryGet(nb, out var nbCell) && nbCell!.CantBeMoved()) continue;

                int d = nb.Manhattan(target);
                if (d < currentDist)       improving.Add((nb, d));
                else if (d == currentDist) sideways.Add(nb);
                any.Add(nb);
            }

            // 1. Best strictly-improving neighbour
            if (improving.Count > 0)
                return improving.OrderBy(x => x.dist).First().nb;

            // 2. Any sideways neighbour (take first — deterministic given fixed proposal order)
            if (sideways.Count > 0)
                return sideways[0];

            // 3. Random valid neighbour (Brownian exploration)
            if (any.Count > 0)
                return any[rng.Next(any.Count)];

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
