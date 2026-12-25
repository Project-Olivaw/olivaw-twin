import type { Comparison, CompareRow } from '@/lib/types';
import { decimalsFor, num, shown, type Angles } from '@/lib/units';

interface Props {
  comparison: Comparison | null;
  error: string | null;
  angles: Angles;
}

function Row({ row, angles }: { row: CompareRow; angles: Angles }) {
  const { label, factor } = shown(row.unit, angles);
  const size = Math.max(...[row.a.mean, row.b.mean, row.a.swing, row.b.swing, row.rmse].map((x) => Math.abs(x ?? 0))) * factor;
  const d = Math.max(0, decimalsFor(size) - 1);
  const value = (x: number | null) => num(x === null ? null : x * factor, d);
  // the server says 0 Hz when no rhythm stands out
  const hz = (x: number | null) => (x ? num(x, 2) : 'none');
  return (
    <tr>
      <th scope="row"><span className="mono">{row.signal}</span> <span className="unit">{label}</span></th>
      <td>{value(row.a.mean)}</td>
      <td>{value(row.b.mean)}</td>
      <td>{value(row.a.swing)}</td>
      <td>{value(row.b.swing)}</td>
      <td>{hz(row.a.rhythm)}</td>
      <td>{hz(row.b.rhythm)}</td>
      <td>{value(row.rmse)}</td>
      <td>{num(row.match, 2)}</td>
    </tr>
  );
}

/** How far apart the two runs are: one number, what to be careful about, and every shared signal. */
export function ComparePanel({ comparison: c, error, angles }: Props) {
  if (error) return <div className="pad"><p className="notice bad" role="alert">These two runs cannot be compared: {error}</p></div>;
  if (!c) return <p className="empty">Comparing</p>;
  const moved = c.lag === 0 ? 'B starts with A' : `B is moved ${num(Math.abs(c.lag), 2)} s ${c.lag > 0 ? 'later' : 'earlier'}`;
  return (
    <div className="compare">
      <div className="gap">
        <p className="number">{num(c.score, 3)}</p>
        <div>
          <h3>Overall gap</h3>
          <p className="quiet">0 is identical. 1 means they differ by as much as the signals are large.</p>
          <p className="quiet">
            {c.aligned_by === 'nothing' ? 'Not lined up: the runs share no signal to do it by.' : `${moved}, lined up by ${c.aligned_by} (match ${num(c.correlation, 2)}).`}
          </p>
        </div>
      </div>
      {c.warnings.map((w) => <p key={w} className="notice">Careful: {w}</p>)}
      <div className="table scroll">
        <table>
          <caption className="sr">Every signal both runs have</caption>
          <thead>
            <tr>
              <th rowSpan={2} scope="col">Signal</th>
              <th colSpan={2} scope="colgroup">Average</th>
              <th colSpan={2} scope="colgroup">Swing</th>
              <th colSpan={2} scope="colgroup">Rhythm, Hz</th>
              <th rowSpan={2} scope="col">Error</th>
              <th rowSpan={2} scope="col">Match</th>
            </tr>
            <tr>
              {[1, 2, 3].map((i) => [
                <th key={`a${i}`} scope="col"><i className="key" /> A</th>,
                <th key={`b${i}`} scope="col"><i className="key b" /> B</th>,
              ])}
            </tr>
          </thead>
          <tbody>{c.rows.map((r) => <Row key={r.signal} row={r} angles={angles} />)}</tbody>
        </table>
      </div>
      <p className="quiet legend">
        Swing is the standard deviation. Error is the typical distance between the two curves (root mean square). Match is 1 when
        they have the same shape, 0 when they have nothing in common. Rhythm is “none” when no frequency stands out.
      </p>
    </div>
  );
}
