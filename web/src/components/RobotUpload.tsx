// Upload a robot package for this tab's stack: a zip with every file it needs to start
// (Motion Plan: URDF, SRDF, kinematics / joint limits / controllers yaml; Navigation:
// URDF, nav2_params.yaml, SLAM settings). smabo-ros's screen server (ui_server,
// /api/robots) finds the files by name and content and says what is missing; a
// complete package is saved in ~/smabo-robot and joins the stack's model choices.
import { useCallback, useEffect, useRef, useState } from 'react';
import { sendRobotCommand, type RobotState, type Stack } from '../ros/useRosState';
import { tr } from '../i18n';

type Item = { role: string; label: string; required: boolean; files: string[]; ok: boolean };
type Result = {
  name: string; kind: Stack; ok: boolean; saved: boolean; source: string;
  items: Item[]; errors: string[]; warnings: string[]; skipped: number;
};
type Connection = 'servo' | 'driver';
type Pkg = { name: string; kind: Stack; source: string; connection?: Connection };

const NAME = /^[A-Za-z0-9_-]{1,40}$/;

/** the files each stack needs (robot_package.NEEDS on the server) */
const NEEDS: Record<Stack, string[]> = {
  plan: [
    'the whole robot\'s URDF (or xacro) and its meshes',
    'SRDF',
    'kinematics.yaml',
    'joint_limits.yaml',
    'moveit_controllers.yaml',
    'ompl_planning.yaml (optional: smabo\'s is used without one)',
  ],
  nav: [
    'the whole robot\'s URDF (or xacro, with base_link and laser) and its meshes',
    'nav2_params.yaml',
    'SLAM\'s settings (Cartographer\'s .lua or slam_toolbox\'s .yaml)',
  ],
};

/** "Add a robot model": a button by the model choice that opens the upload over the screen. */
export function AddRobotModel({ stack, robot }: { stack: Stack; robot: RobotState | null }) {
  const ref = useRef<HTMLDialogElement>(null);
  const [open, setOpen] = useState(false);
  return (
    <>
      <button onClick={() => { setOpen(true); ref.current?.showModal(); }}>{tr('Add a robot model')}</button>
      <dialog ref={ref} className="pkg-dialog" onClose={() => setOpen(false)}
        onClick={e => { if (e.target === ref.current) ref.current?.close(); }}>
        <div className="pkg-dialog-head">
          <span className="card-title">{tr('Add a robot model')}</span>
          <button onClick={() => ref.current?.close()} aria-label={tr('Close')}>✕</button>
        </div>
        {open && <RobotUpload stack={stack} robot={robot} />}
      </dialog>
    </>
  );
}

async function call<T>(method: string, path: string, body?: Blob): Promise<T> {
  let r: Response;
  try {
    r = await fetch(`/api/robots${path}`, { method, body, headers: body ? { 'Content-Type': 'application/zip' } : {} });
  } catch {
    throw new Error(tr('smabo-ros\'s screen server did not answer (open the screen from smabo-ros, port 9091)'));
  }
  const data = await r.json().catch(() => null);
  if (!r.ok || !data) throw new Error(data?.error ?? `HTTP ${r.status}`);
  return data as T;
}

export function RobotUpload({ stack, robot }: { stack: Stack; robot: RobotState | null }) {
  const [pkgs, setPkgs] = useState<Pkg[]>([]);
  const [name, setName] = useState('');
  const [file, setFile] = useState<File | null>(null);
  const [connection, setConnection] = useState<Connection>('servo');
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const [result, setResult] = useState<Result | null>(null);

  const refresh = useCallback(async () => {
    try {
      setPkgs((await call<{ packages: Pkg[] }>('GET', '')).packages.filter(p => p.kind === stack));
    } catch (e) { setError((e as Error).message); }
  }, [stack]);
  useEffect(() => { refresh(); }, [refresh]);

  const upload = async () => {
    if (!file) return;
    const n = name || file.name.replace(/\.zip$/i, '');
    if (!NAME.test(n)) { setError(tr('the name must be 1-40 letters, digits, _ or -')); return; }
    setBusy(true); setError(''); setResult(null);
    try {
      const r = await call<Result>('POST', `/${encodeURIComponent(n)}?kind=${stack}&connection=${connection}`, file);
      setResult(r);
      if (r.saved) {
        await refresh();
        const st = robot?.stacks[stack];
        // uploaded again while it runs: read the new files and restart
        if (st?.enabled && st.robot === r.source) setError(await sendRobotCommand({ op: 'reload_stack', stack }));
      }
    } catch (e) { setError((e as Error).message); }
    setBusy(false);
  };

  const remove = async (p: Pkg) => {
    if (!window.confirm(tr('Delete the uploaded package {name}? This cannot be undone.', { name: p.name }))) return;
    try { await call('DELETE', `/${encodeURIComponent(p.name)}`); setResult(null); await refresh(); }
    catch (e) { setError((e as Error).message); }
  };

  const st = robot?.stacks[stack];
  const use = async (source: string) => setError(await sendRobotCommand({ op: 'set_model', stack, robot: source }));

  return (
    <div className="pkg-upload">
      <p className="pkg-help">
        {tr('Upload a zip file with the following files {stack} needs.', { stack: tr(stack === 'plan' ? 'Motion Plan' : 'Navigation') })}
        <br />
        {tr('(The uploaded files are kept in ~/smabo-robot on the PC smabo-ros runs on.)')}
      </p>
      <ul className="pkg-needs">
        {NEEDS[stack].map(n => <li key={n}>{tr(n)}</li>)}
      </ul>

      {pkgs.length > 0 && (
        <ul className="pkg-list">
          {pkgs.map(p => (
            <li key={p.name}>
              <span className="pkg-name">{p.name}
                {p.connection === 'driver' && <span className="pkg-dim"> {tr('(its own ROS 2 driver)')}</span>}
              </span>
              {st?.robot === p.source
                ? <span className="pkg-dim">{tr('in use')}</span>
                : <button disabled={robot?.busy} onClick={() => use(p.source)}>{tr('Use')}</button>}
              <button className="danger" onClick={() => remove(p)}>{tr('Delete')}</button>
            </li>
          ))}
        </ul>
      )}

      <label className="servo-row">
        {tr('Name')}
        <input value={name} placeholder={file ? file.name.replace(/\.zip$/i, '') : 'my_robot'}
          onChange={e => setName(e.target.value.trim())} />
      </label>
      <label className="servo-row">
        {tr(stack === 'plan' ? 'What moves the arm' : 'What moves the base')}
        <select value={connection} onChange={e => setConnection(e.target.value as Connection)}>
          <option value="servo">{tr(stack === 'plan' ? 'Servos on the ESP32' : 'Wheels on the ESP32')}</option>
          <option value="driver">{tr(stack === 'plan' ? 'The arm\'s own ROS 2 driver' : 'The base\'s own ROS 2 driver')}</option>
        </select>
      </label>
      {stack === 'nav' && connection === 'driver' && (
        <p className="pkg-dim">{tr('Start the driver yourself, on the same ROS 2 network. It takes /robot/cmd_vel (not /cmd_vel) and publishes /odom, its tf and /scan.')}</p>
      )}
      {stack === 'plan' && connection === 'driver' && (
        <p className="pkg-dim">{tr('Start the driver yourself, on the same ROS 2 network. It takes the actions in moveit_controllers.yaml and publishes /joint_states.')}</p>
      )}
      <input type="file" accept=".zip,application/zip" onChange={e => { setFile(e.target.files?.[0] ?? null); setResult(null); }} />
      <div className="nav-row">
        <button className="primary" disabled={!file || busy} onClick={upload}>
          {busy ? tr('checking…') : tr('Upload and check')}
        </button>
      </div>
      {error && <div className="model-error">{error}</div>}

      {result && (
        <div className="pkg-result">
          <ul className="pkg-checks">
            {result.items.map(i => (
              <li key={i.role} className={i.ok ? 'ok' : 'ng'}>
                <span>{i.ok ? '✓' : '✗'}</span>
                <span>{i.label}{!i.required && <span className="pkg-dim"> {tr('(optional)')}</span>}</span>
                <span className="pkg-dim">{i.files.length ? i.files.join(', ') : (i.required ? tr('not found') : tr('not given: smabo\'s is used'))}</span>
              </li>
            ))}
          </ul>
          {result.errors.map(e => <div key={e} className="model-error">✗ {e}</div>)}
          {result.warnings.map(w => <div key={w} className="model-warning">⚠ {w}</div>)}
          {result.skipped > 0 && <div className="pkg-dim">{tr('({n} other files were left out)', { n: result.skipped })}</div>}
          {result.saved
            ? <div className="nav-row">
                <span>{tr('saved as {name}', { name: result.name })}</span>
                {st?.robot !== result.source && <button className="primary" disabled={robot?.busy} onClick={() => use(result.source)}>{tr('Use')}</button>}
              </div>
            : <div className="model-error">{tr('not saved: fix the zip and upload it again')}</div>}
        </div>
      )}
    </div>
  );
}
