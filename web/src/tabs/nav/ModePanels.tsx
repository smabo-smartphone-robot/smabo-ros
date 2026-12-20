// The Navigation tab's two sub-tabs: SLAM (build a map and save it) and Navigation
// (navigate on a saved map with AMCL). Both run in smabo-ros's nav container, which
// runs Nav2 once it is started (Start Nav2); nav_manager there switches
// between SLAM and AMCL without restarting Nav2:
//   /nav/start_mapping, save_map, start_navigation, stop (services) → it answers once done
//   /nav/state (smabo_interfaces/NavState, latched)                 ←
import { useEffect, useState } from 'react';
import { rosClient } from '../../ros/ros';
import type { ConnStatus } from '../../ws/types';
import type { RobotState } from '../../ros/useRosState';
import { stackSummary, TONE_COLOR, StackControls } from '../../components/StackBar';
import { usePersistentState } from '../../hooks/usePersistentState';
import { useConnectThenStart } from '../../ros/useConnectThenStart';
import { tr } from '../../i18n';

export interface SavedMap { name: string; saved: { sec: number; nanosec: number }; resolution: number }

/** smabo_interfaces/msg/NavState */
export interface NavManagerState {
  mode: 'off' | 'mapping' | 'navigation';
  map: string;
  busy: boolean;
  message: string;
  maps_dir: string;
  /** the saved maps, newest first */
  maps: SavedMap[];
}

/** nav_manager's state while the nav container runs (its last /nav/state stays
 *  latched after it stops, so it is ignored otherwise). */
export function useNavManager(rosStatus: ConnStatus, active: boolean): NavManagerState | null {
  const [latest, setLatest] = useState<NavManagerState | null>(null);
  useEffect(() => {
    if (rosStatus !== 'connected') { setLatest(null); return; }
    return rosClient.subscribe<NavManagerState>('/nav/state', 'smabo_interfaces/msg/NavState', setLatest);
  }, [rosStatus]);
  return active ? latest : null;
}

const NAV_SERVICES = {
  start_mapping: 'std_srvs/srv/Trigger',
  stop: 'std_srvs/srv/Trigger',
  save_map: 'smabo_interfaces/srv/SaveMap',
  start_navigation: 'smabo_interfaces/srv/StartNavigation',
} as const;

/** Ask nav_manager, and wait until it is done: true when it is. `failed`: why the last one was not. */
function useNavCommand() {
  const [failed, setFailed] = useState('');
  const call = async (name: keyof typeof NAV_SERVICES, req: { name?: string } = {}): Promise<boolean> => {
    setFailed('');
    try {
      // map_saver gives up after 40 s; AMCL takes up to 36 s to start
      const r = await rosClient.callService<{ success: boolean; message: string }>(`/nav/${name}`, NAV_SERVICES[name], req, 60000);
      if (!r.success) setFailed(r.message);
      return r.success;
    } catch (e) {
      setFailed((e as Error).message);
      return false;
    }
  };
  return { call, failed };
}

/** "a new map by SLAM" (no saved map picked) */
export const NEW_MAP = '';

/** The saved map to keep selected: the current one while it still exists, else the newest. */
export function pickStartMap(current: string | null, maps: { name: string }[]): string {
  if (current === NEW_MAP || (current && maps.some(m => m.name === current))) return current;
  return maps[0]?.name ?? NEW_MAP;
}

function defaultName(): string {
  const d = new Date();
  const p = (n: number) => String(n).padStart(2, '0');
  return `map_${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}`;
}

const savedAt = (t: SavedMap['saved']): string => new Date(t.sec * 1000).toLocaleString();

interface PanelProps {
  rosStatus: ConnStatus;
  host: string;              // smabo-ros, connected to by a Start button
  state: RobotState | null;
  nm: NavManagerState | null;
}

/** what is running, in this sub-tab's words */
function StatusLine({ rosStatus, state, nm, failed }: PanelProps & { failed: string }) {
  let { text, tone } = stackSummary(rosStatus, state, 'nav');
  if (nm && state?.stacks.nav.running) {
    text = nm.mode === 'mapping' ? tr('SLAM: building a map')
      : nm.mode === 'navigation' ? tr('Navigation: on {map}', { map: nm.map })
      : tr('Nav2 running, no map');
    if (nm.busy) { text += tr(' (working…)'); tone = 'busy'; }
  }
  return (
    <>
      <div className="mode-bar">
        <span className="mode-dot" style={{ background: TONE_COLOR[tone] }} />
        <span className="mode-text">{text}</span>
      </div>
      <StackControls stack="nav" rosStatus={rosStatus} state={state} />
      {nm?.message && <div className="nav-hint">{nm.message}</div>}
      {failed && failed !== nm?.message && <div className="model-error">{failed}</div>}
    </>
  );
}

/** commands go to nav_manager, so the nav container must run and have reported in */
function canCommand({ rosStatus, state, nm }: PanelProps) {
  return rosStatus === 'connected' && !!state?.stacks.nav.running && !!nm && !nm.busy;
}

/** The one Start / Stop button: Stop while this sub-tab's side (SLAM or AMCL) runs,
 *  else Start (which switches over from the other side). */
export function toggleState(want: 'mapping' | 'navigation', nm: NavManagerState | null): 'start' | 'stop' {
  return nm?.mode === want ? 'stop' : 'start';
}

/** The warning to confirm before starting one side while the other runs, or null. */
export function switchWarning(want: 'mapping' | 'navigation', nm: NavManagerState | null, pick = ''): string | null {
  if (!nm) return null;
  if (want === 'mapping' && nm.mode === 'navigation') {
    return tr('Navigation on "{map}" is running. Stop it and start SLAM?', { map: nm.map });
  }
  if (want === 'navigation' && nm.mode === 'mapping') {
    return tr('SLAM is running. Stop it and start navigation on "{map}"? A map you have not saved will be lost.', { map: pick });
  }
  return null;
}

function ToggleButton({ p, want, label, onStart, onStop, startOk = true, title, warning }: {
  p: PanelProps; want: 'mapping' | 'navigation'; label: string;
  onStart: () => void; onStop: () => void; startOk?: boolean; title?: string;
  warning?: string | null;   // asked first when set
}) {
  const st = toggleState(want, p.nm);
  const [asking, setAsking] = useState(false);
  useEffect(() => { if (!warning) setAsking(false); }, [warning]);
  const ok = st === 'start' && canCommand(p) && startOk;
  // also run after connecting, with nav_manager's state by then: confirm a switch, or
  // do nothing when this side already runs (or, say, there is no saved map)
  const act = () => { if (!ok) return; if (warning) setAsking(true); else onStart(); };
  const { press, connecting } = useConnectThenStart(p.host, canCommand(p), act);
  const connected = p.rosStatus === 'connected';
  if (st === 'stop') {
    return (
      <button className="danger" onClick={onStop}
        disabled={p.rosStatus !== 'connected' || !!p.nm?.busy}>{tr('Stop')}</button>
    );
  }
  return (
    <>
      <button onClick={press} disabled={connecting || asking || (connected && !ok)}
        title={connected ? title : tr('connects to smabo-ros, then starts')}>
        {connecting ? tr('Connecting…') : label}
      </button>
      {asking && warning && (
        <div className="nav-confirm" role="alertdialog" aria-label={tr('confirm switch')}>
          <span>{warning}</span>
          <div className="nav-row">
            <button className="danger" disabled={!ok}
              onClick={() => { setAsking(false); onStart(); }}>{tr('Stop and start')}</button>
            <button onClick={() => setAsking(false)}>{tr('Cancel')}</button>
          </div>
        </div>
      )}
    </>
  );
}

export function SlamPanel(p: PanelProps) {
  const { nm } = p;
  const { call, failed } = useNavCommand();
  const [name, setName] = useState(defaultName);
  const ready = canCommand(p);
  const mapping = nm?.mode === 'mapping';
  const nameOk = /^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$/.test(name);

  const start = () => call('start_mapping');

  // Save, then stop SLAM once the map is written (kept running when saving failed)
  const [saving, setSaving] = useState(false);
  const save = async () => {
    setSaving(true);
    const ok = await call('save_map', { name });
    setSaving(false);
    if (ok) {
      call('stop');
      setName(defaultName());
    }
  };

  return (
    <>
      <StatusLine {...p} failed={failed} />
      <div className="nav-step">{tr('1. Build a map')}</div>
      <div className="nav-row">
        <ToggleButton p={p} want="mapping" label={tr('Start SLAM')} onStart={start} onStop={() => call('stop')}
          warning={switchWarning('mapping', nm)}
          title={tr('Start SLAM with an empty map')} />
      </div>
      <div className="nav-hint">{tr('Drive smabo around with smabo-web\'s Drive tab; the map grows in the view.')}</div>

      <div className="nav-step">{tr('2. Save it')}</div>
      <div className="nav-row">
        <input value={name} onChange={e => setName(e.target.value)} aria-label={tr('map name')}
          className={nameOk ? '' : 'invalid'} style={{ flex: 1, minWidth: 0 }} />
        <button onClick={save} disabled={!ready || !mapping || !nameOk || saving}
          title={mapping ? tr('Save the map, then stop SLAM') : tr('Start SLAM first')}>
          {saving ? tr('Saving…') : tr('Save')}
        </button>
      </div>
      <div className="nav-hint">{tr('Saving stops SLAM; navigate on the map in the Navigation tab.')}</div>
      {!nameOk && <div className="nav-hint">{tr('letters, digits, _ . - only')}</div>}
      {nm?.maps_dir && <div className="nav-hint">{tr('saved in')} {nm.maps_dir}</div>}
    </>
  );
}

export function NavPanel(p: PanelProps) {
  const { nm } = p;
  const { call, failed } = useNavCommand();
  const maps = nm?.maps ?? [];
  const [chosen, setChosen] = usePersistentState<string | null>('nav.mapPick', null,
    (v): v is string | null => v === null || typeof v === 'string');
  const navigating = nm?.mode === 'navigation';
  // while navigating, the map in use (stop to pick another)
  const pick = navigating && nm ? nm.map : pickStartMap(chosen === NEW_MAP ? null : chosen, maps);
  const start = () => call('start_navigation', { name: pick });

  return (
    <>
      <StatusLine {...p} failed={failed} />
      <div className="nav-step">{tr('Map')}</div>
      <div className="nav-row">
        <select value={pick} onChange={e => setChosen(e.target.value)} disabled={!maps.length || navigating}
          aria-label={tr('saved map')} style={{ flex: 1, minWidth: 0 }}>
          {!maps.length && <option value="">{tr('(no saved maps — build one in SLAM)')}</option>}
          {maps.map(m => (
            <option key={m.name} value={m.name}>{m.name} · {savedAt(m.saved)}</option>
          ))}
        </select>
      </div>
      <div className="nav-row">
        <ToggleButton p={p} want="navigation" label={tr('Start Navigation')} onStart={start} onStop={() => call('stop')} startOk={!!pick}
          warning={switchWarning('navigation', nm, pick)}
          title={tr('Navigate on this map (AMCL)')} />
      </div>
    </>
  );
}
