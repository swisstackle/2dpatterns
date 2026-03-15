using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace CellPatterns.Core
{
    public readonly struct Pos : IEquatable<Pos>
    {
        public int X { get; }
        public int Y { get; }

        public Pos(int x, int y) { X = x; Y = y; }

        public int Manhattan(Pos other) => Math.Abs(X - other.X) + Math.Abs(Y - other.Y);

        public bool Equals(Pos other) => X == other.X && Y == other.Y;
        public override bool Equals(object? obj) => obj is Pos p && Equals(p);
        public override int GetHashCode() => HashCode.Combine(X, Y);
        public static bool operator ==(Pos a, Pos b) => a.Equals(b);
        public static bool operator !=(Pos a, Pos b) => !a.Equals(b);
        public override string ToString() => $"({X},{Y})";
    }

    public class Cell
    {
        public string Name { get; set; }
        public int Value { get; set; }
        public Pos Position { get; set; }

        private readonly bool _cantBeMoved;
        private readonly bool _cantMove;

        public bool CantBeMoved() => _cantBeMoved;
        public bool CantMove() => _cantMove;

        public Cell(string name, int value, Pos position, bool cantBeMoved = false, bool cantMove = false)
        {
            Name = name;
            Value = value;
            Position = position;
            _cantBeMoved = cantBeMoved;
            _cantMove = cantMove;
        }
    }

    public class Grid
    {
        public int Width { get; }
        public int Height { get; }

        private readonly Dictionary<Pos, Cell> _cells = new();

        public Grid(int width, int height)
        {
            Width = width;
            Height = height;
        }

        public void Place(Cell cell)
        {
            _cells[cell.Position] = cell;
        }

        public void RemoveAt(Pos pos)
        {
            _cells.Remove(pos);
        }

        public bool TryGet(Pos pos, out Cell? cell) => _cells.TryGetValue(pos, out cell);

        public bool IsOccupied(Pos pos) => _cells.ContainsKey(pos);

        public bool InBounds(Pos pos) => pos.X >= 0 && pos.X < Width && pos.Y >= 0 && pos.Y < Height;

        public IEnumerable<Pos> NeighborPositions(Pos pos)
        {
            var candidates = new[]
            {
                new Pos(pos.X - 1, pos.Y),
                new Pos(pos.X + 1, pos.Y),
                new Pos(pos.X, pos.Y - 1),
                new Pos(pos.X, pos.Y + 1)
            };
            return candidates.Where(InBounds);
        }

        /// <summary>
        /// Applies a move or swap.
        /// If <paramref name="to"/> is unoccupied, moves the cell from <paramref name="from"/> to <paramref name="to"/>.
        /// If <paramref name="to"/> is occupied, swaps the two cells.
        /// </summary>
        public void ApplyMove(Pos from, Pos to)
        {
            if (!_cells.TryGetValue(from, out var movingCell))
                throw new InvalidOperationException($"No cell at {from}");

            if (_cells.TryGetValue(to, out var targetCell))
            {
                // Swap
                movingCell.Position = to;
                targetCell.Position = from;
                _cells[to] = movingCell;
                _cells[from] = targetCell;
            }
            else
            {
                // Move
                movingCell.Position = to;
                _cells[to] = movingCell;
                _cells.Remove(from);
            }
        }

        /// <summary>
        /// Simulates all proposed moves and checks whether the resulting set of
        /// non-CantBeMoved occupied positions still forms a single 4-connected component.
        /// CantBeMoved cells are permanent fixtures and are excluded from the connectivity check.
        /// </summary>
        public bool IsConnectedAfterApplyingMoves(IEnumerable<(Pos from, Pos to)> moves)
        {
            // Only track moveable (non-fixed) cells for connectivity
            var occupied = new HashSet<Pos>(
                _cells.Where(kv => !kv.Value.CantBeMoved()).Select(kv => kv.Key));

            return IsConnectedAfterApplyingMoves(moves, occupied);
        }

        /// <summary>
        /// Simulates all proposed moves starting from an explicit <paramref name="startOccupied"/>
        /// set and checks connectivity of the result.  Used for cumulative tick-level checks where
        /// the caller supplies the original-tick occupied set rather than the current grid state.
        /// </summary>
        public bool IsConnectedAfterApplyingMoves(
            IEnumerable<(Pos from, Pos to)> moves,
            IEnumerable<Pos> startOccupied)
        {
            var occupied = new HashSet<Pos>(startOccupied);

            foreach (var (from, to) in moves)
            {
                if (!occupied.Contains(from)) continue; // nothing moveable here

                bool toOccupied = occupied.Contains(to);

                if (toOccupied)
                {
                    // Swap: both positions remain occupied — set unchanged
                }
                else
                {
                    // Move: from becomes empty, to becomes occupied
                    occupied.Remove(from);
                    occupied.Add(to);
                }
            }

            return IsConnected(occupied);
        }

        /// <summary>
        /// Returns the first step on the shortest path from <paramref name="from"/> to
        /// <paramref name="to"/> through EMPTY cells only, treating both CantBeMoved cells
        /// and occupied non-fixed cells as obstacles for routing purposes.
        /// Returns null when already at target or no empty-cell path exists.
        /// Callers that need to route through occupied cells (swaps) should use
        /// the local-greedy fallback in their own proposal logic.
        /// </summary>
        public Pos? FindNextStep(Pos from, Pos to)
        {
            if (from == to) return null;
            return BfsNextStep(from, to);
        }

        private Pos? BfsNextStep(Pos from, Pos to)
        {
            var prev = new Dictionary<Pos, Pos> { [from] = from };
            var queue = new Queue<Pos>();
            queue.Enqueue(from);

            while (queue.Count > 0)
            {
                var cur = queue.Dequeue();
                if (cur == to) break;

                foreach (var nb in NeighborPositions(cur))
                {
                    if (prev.ContainsKey(nb)) continue;

                    // Only route through genuinely empty cells
                    if (!IsOccupied(nb))
                    {
                        prev[nb] = cur;
                        queue.Enqueue(nb);
                    }
                }
            }

            if (!prev.ContainsKey(to)) return null;

            var step = to;
            while (prev[step] != from)
                step = prev[step];
            return step;
        }

        private static bool IsConnected(HashSet<Pos> occupied)
        {
            if (occupied.Count == 0) return true;

            var start = occupied.First();
            var visited = new HashSet<Pos>();
            var queue = new Queue<Pos>();
            queue.Enqueue(start);
            visited.Add(start);

            while (queue.Count > 0)
            {
                var cur = queue.Dequeue();
                foreach (var nb in new[]
                {
                    new Pos(cur.X - 1, cur.Y),
                    new Pos(cur.X + 1, cur.Y),
                    new Pos(cur.X, cur.Y - 1),
                    new Pos(cur.X, cur.Y + 1)
                })
                {
                    if (occupied.Contains(nb) && !visited.Contains(nb))
                    {
                        visited.Add(nb);
                        queue.Enqueue(nb);
                    }
                }
            }

            return visited.Count == occupied.Count;
        }

        public IReadOnlyList<Pos> OccupiedPositions() => _cells.Keys.ToList();

        /// <summary>
        /// Renders the grid to a string, using <paramref name="legend"/> to map cell values to characters.
        /// Unoccupied cells are shown as '.'.
        /// </summary>
        public string Render(Dictionary<int, char> legend)
        {
            var sb = new StringBuilder();
            for (int y = Height - 1; y >= 0; y--)
            {
                for (int x = 0; x < Width; x++)
                {
                    var pos = new Pos(x, y);
                    if (_cells.TryGetValue(pos, out var cell))
                    {
                        char ch = legend.TryGetValue(cell.Value, out var c) ? c : '?';
                        sb.Append(ch);
                    }
                    else
                    {
                        sb.Append('.');
                    }
                }
                sb.AppendLine();
            }
            return sb.ToString();
        }
    }
}
