import { LivePage } from '@/features/live/LivePage';
import { RunsPage } from './RunsPage';
import { TopBar } from './TopBar';
import { useAngles } from './useAngles';
import { useRoute } from './useRoute';

export function App() {
  const route = useRoute();
  const [angles, setAngles] = useAngles();
  return (
    <div className={`layout page-${route.page}`}>
      <TopBar page={route.page} angles={angles} onAngles={setAngles} />
      {route.page === 'live' ? <LivePage angles={angles} /> : <RunsPage a={route.a} b={route.b} angles={angles} />}
    </div>
  );
}
