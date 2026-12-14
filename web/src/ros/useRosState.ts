// Shared ROS state for the Navigation and Motion Plan tabs, both fed over
// rosbridge from smabo-ros's core:
//   /robot/state        (std_msgs/String, JSON, latched) ← robot_manager
//   /robot/command      (std_msgs/String, JSON)          → robot_manager
//   /robot_description  (std_msgs/String, latched)      ← robot_state_publisher
// Each stack (nav: Nav2, plan: MoveIt2) runs in its own container on the robot
// model it uses (e.g. navigation: mobile, motion planning: arm) and is started and
// stopped from its tab on its own, so either or both run. The URDF is the running
// stacks' models merged.
import { useEffect, useState } from 'react';
import { rosClient } from './ros';
import type { ConnStatus } from '../ws/types';

export type Stack = 'nav' | 'plan';

export interface StackState {
  /** the model it uses (a shipped name or a file path) */
  robot: string;
  /** started from the screen */
  enabled: boolean;
  /** its container is up (its stack_runner) */
  available: boolean;
  /** it is ready (bt_navigator / move_group is running) */
  running: boolean;
  /** things to check that do not stop it (plan: the arm's joints vs the ESP32's servos) */
  warnings?: string[];
}

/** a robot model to choose from */
export interface RobotModel {
  name: string;
  /** what names it in commands: a shipped name or a file path */
  source: string;
  stacks: Record<Stack, boolean>;
}

export interface RobotState {
  /** the URDF's model: the running stacks' models merged (e.g. "mobile + arm") */
  robot: string;
  model: Record<string, string>;
  robots: RobotModel[];
  stacks: Record<Stack, StackState>;
  /** changing the URDF */
  busy: boolean;
  message: string;
  /** the last command failed, or the model could not be read */
  error: string;
}

export interface SavedMap { name: string; saved?: string }

const stack = (v: unknown): StackState => {
  const o = (v && typeof v === 'object' ? v : {}) as Record<string, unknown>;
  return { robot: String(o.robot ?? ''), enabled: o.enabled === true, available: o.available === true, running: o.running === true,
           warnings: Array.isArray(o.warnings) ? o.warnings.map(String) : [] };
};

const robotModel = (v: unknown): RobotModel | null => {
  const o = (v && typeof v === 'object' ? v : {}) as Record<string, unknown>;
  if (typeof o.name !== 'string' || typeof o.source !== 'string') return null;
  const st = (o.stacks && typeof o.stacks === 'object' ? o.stacks : {}) as Record<string, unknown>;
  return { name: o.name, source: o.source, stacks: { nav: st.nav === true, plan: st.plan === true } };
};

export function parseRobotState(text: string): RobotState | null {
  try {
    const s = JSON.parse(text);
    if (!s || typeof s !== 'object' || typeof s.robot !== 'string' || !s.stacks || typeof s.stacks !== 'object') return null;
    return {
      robot: s.robot,
      model: s.model && typeof s.model === 'object' ? s.model : {},
      robots: Array.isArray(s.robots) ? s.robots.map(robotModel).filter((r: RobotModel | null): r is RobotModel => !!r) : [],
      stacks: { nav: stack(s.stacks.nav), plan: stack(s.stacks.plan) },
      busy: s.busy === true,
      message: String(s.message ?? ''),
      error: String(s.error ?? ''),
    };
  } catch {
    return null;
  }
}

/** robot_manager's state, or null before it has said anything (or when not connected). */
export function useRobotState(rosStatus: ConnStatus): RobotState | null {
  const [state, setState] = useState<RobotState | null>(null);
  useEffect(() => {
    if (rosStatus !== 'connected') { setState(null); return; }
    return rosClient.subscribe<{ data: string }>('/robot/state', 'std_msgs/msg/String', m => {
      const s = parseRobotState(m.data);
      if (s) setState(s);
    });
  }, [rosStatus]);
  return state;
}

/** The URDF robot_state_publisher publishes (null until it arrives). */
export function useRobotDescription(rosStatus: ConnStatus): string | null {
  const [urdf, setUrdf] = useState<string | null>(null);
  useEffect(() => {
    if (rosStatus !== 'connected') { setUrdf(null); return; }
    return rosClient.subscribe<{ data: string }>('/robot_description', 'std_msgs/msg/String', m => {
      if (m.data) setUrdf(prev => (prev === m.data ? prev : m.data));
    });
  }, [rosStatus]);
  return urdf;
}

export type RobotCommand =
  | { op: 'start' | 'stop'; stack: Stack }          // start / stop this stack (not the other)
  | { op: 'reload'; stack: Stack }                   // read its model's files again (restarts it)
  | { op: 'assign'; stack: Stack; robot: string };  // the model this stack uses

export function sendRobotCommand(cmd: RobotCommand): void {
  rosClient.publish('/robot/command', { data: JSON.stringify(cmd) });
}
