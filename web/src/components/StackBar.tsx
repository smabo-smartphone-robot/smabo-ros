// This tab's stack (Navigation: nav = Nav2, Motion Plan: plan = MoveIt2): whether it
// runs, the robot model it uses, and Start / Stop. Each stack runs in its own
// container (always up) and is started and stopped on its own, so starting one
// never stops the other. While not connected, Connect opens smabo-ros's rosbridge.
import { useState } from 'react';
import type { ConnStatus } from '../ws/types';
import { sendRobotCommand, type RobotCommand, type RobotState, type Stack } from '../ros/useRosState';
import { rosClient } from '../ros/ros';
import { tr } from '../i18n';
import { AddRobotModel } from './RobotUpload';

export const STACK_NAME: Record<Stack, string> = { nav: 'Navigation', plan: 'Motion Plan' };

export type Tone = 'ok' | 'busy' | 'off' | 'err';

export function stackSummary(rosStatus: ConnStatus, s: RobotState | null, stack: Stack): { text: string; tone: Tone } {
  if (rosStatus === 'connecting') return { text: tr('connecting to smabo-ros…'), tone: 'busy' };
  if (rosStatus === 'error') return { text: tr('smabo-ros\'s rosbridge not reachable (is smabo-ros running?)'), tone: 'err' };
  if (rosStatus !== 'connected') return { text: tr('smabo-ros not connected'), tone: 'off' };
  if (!s) return { text: tr('no robot state from smabo-ros (rebuild the images)'), tone: 'err' };
  const name = tr(STACK_NAME[stack]);
  const st = s.stacks[stack];
  if (!st.available) {
    return { text: tr('the {container} container is not running (docker compose up core {container})', { container: stack }), tone: 'err' };
  }
  if (s.busy) return { text: tr('changing the robot model…'), tone: 'busy' };
  if (!st.enabled) return { text: tr('{stack}: stopped', { stack: name }), tone: 'off' };
  if (!st.running) return { text: tr('{stack}: starting…', { stack: name }), tone: 'busy' };
  return { text: tr('{stack}: running', { stack: name }), tone: 'ok' };
}

export const TONE_COLOR: Record<Tone, string> = { ok: 'var(--green)', busy: 'var(--orange)', off: 'var(--dim)', err: 'var(--accent)' };

/** what the Start / Stop button names: the stack's software */
export const STACK_SOFTWARE: Record<Stack, string> = { nav: 'Nav2', plan: 'MoveIt' };

/** The model this stack uses and its Start / Stop. Shown once robot_manager has reported. */
export function StackControls({ stack, rosStatus, state }: { stack: Stack; rosStatus: ConnStatus; state: RobotState | null }) {
  const [failed, setFailed] = useState('');
  if (rosStatus !== 'connected' || !state) return null;
  const send = async (cmd: RobotCommand) => setFailed(await sendRobotCommand(cmd));
  const st = state.stacks[stack];
  const choices = state.robots.filter(r => r.stacks[stack]);
  if (st.robot && !choices.some(r => r.source === st.robot)) {
    choices.push({ name: st.robot, source: st.robot, stacks: { nav: stack === 'nav', plan: stack === 'plan' } });
  }
  const sw = STACK_SOFTWARE[stack];
  return (
    <div className="model-picker">
      <div className="model-choice">
        <label htmlFor={`model-${stack}`}>{tr('{stack} uses', { stack: tr(STACK_NAME[stack]) })}</label>
        <span className="model-choice-row">
          <select id={`model-${stack}`} value={st.robot} disabled={state.busy}
            onChange={e => send({ op: 'set_model', stack, robot: e.target.value })}>
            {choices.map(r => <option key={r.source} value={r.source}>{r.name}</option>)}
          </select>
          {/* outside the label: clicks in its dialog must not reach the select */}
          <AddRobotModel stack={stack} robot={state} />
        </span>
      </div>
      {st.enabled
        ? <button className="danger" disabled={state.busy}
            onClick={() => send({ op: 'stop_stack', stack })}>{tr('Stop {sw}', { sw })}</button>
        : <button className="primary" disabled={state.busy || !st.available}
            onClick={() => send({ op: 'start_stack', stack })}>{tr('Start {sw}', { sw })}</button>}
      {(state.error || failed) && <span className="model-error">{state.error || failed}</span>}
      {st.enabled && st.warnings.map(w => <span key={w} className="model-warning">⚠ {w}</span>)}
    </div>
  );
}

export function StackBar({ stack, rosStatus, state, host }: { stack: Stack; rosStatus: ConnStatus; state: RobotState | null; host: string }) {
  const { text, tone } = stackSummary(rosStatus, state, stack);
  return (
    <>
      <div className="mode-bar">
        <span className="mode-dot" style={{ background: TONE_COLOR[tone] }} />
        <span className="mode-text">{text}</span>
        {(rosStatus === 'disconnected' || rosStatus === 'error') && (
          <button onClick={() => rosClient.open(host)}>{tr('Connect')}</button>
        )}
      </div>
      <StackControls stack={stack} rosStatus={rosStatus} state={state} />
    </>
  );
}
