import { useEffect, useState } from 'react';
import type { LiveRun, LiveState } from '@/lib/live';
import { num } from '@/lib/units';

const WORDS: Record<LiveState, string> = {
  connecting: 'Connecting',
  'no server': 'The recorder has stopped',
  'nobody yet': 'Listening, nobody is sending',
  receiving: 'Receiving',
  silent: 'The robot is silent',
};

function look(run: LiveRun) {
  const now = performance.now();
  const rtt = run.latest('link.rtt');
  const lost = run.latest('link.lost');
  return { state: run.state(now), rate: Math.round(run.rate(now)), quiet: run.quiet(now), rtt, lost, robot: run.robot, path: run.path };
}

/** Is somebody sending, how much, and how good the link is. Looked at four times a second. */
export function Status({ run }: { run: LiveRun }) {
  const [s, setS] = useState(() => look(run));
  useEffect(() => {
    const timer = setInterval(() => { setS(look(run)); }, 250);
    return () => { clearInterval(timer); };
  }, [run]);
  const told = s.state === 'receiving' || s.state === 'silent';
  return (
    <section className={`panel status ${s.state.replace(' ', '-')}`} aria-label="Link">
      <p className="state" role="status"><i aria-hidden="true" />{WORDS[s.state]}</p>
      {s.robot && <p><strong>{s.robot}</strong> <span className="quiet">into {s.path}</span></p>}
      {told && (
        <dl>
          <dt>Samples a second</dt><dd className="mono">{s.rate}</dd>
          <dt>Last sample</dt><dd className="mono">{s.quiet < 1 ? 'now' : `${num(s.quiet, 0)} s ago`}</dd>
          <dt>There and back</dt><dd className="mono">{s.rtt === null ? 'not sent' : `${num(s.rtt * 1000, 0)} ms`}</dd>
          <dt>Frames lost</dt><dd className="mono">{s.lost === null ? 'not sent' : num(s.lost, 0)}</dd>
        </dl>
      )}
      {told && s.rtt === null && s.lost === null && <p className="quiet small">The recorder writes the delay and the losses to the file. Open the run when it is finished.</p>}
    </section>
  );
}
