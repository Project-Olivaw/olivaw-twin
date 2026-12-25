import '@fontsource-variable/geist';
import '@fontsource-variable/geist-mono';
import './ui/tokens.css';
import './ui/base.css';
import './app/layout.css';
import './features/runlist/runs.css';
import './features/signals/signals.css';
import './features/timeline/timeline.css';
import './features/compare/compare.css';
import './features/about/about.css';
import './features/live/live.css';
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import { App } from './app/App';

const root = document.getElementById('root');
if (root) createRoot(root).render(<StrictMode><App /></StrictMode>);
