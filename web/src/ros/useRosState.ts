// Shared ROS state for the Navigation and Motion Plan tabs, both fed over
// rosbridge from smabo-ros's core:
//   /robot/state        (smabo_interfaces/RobotState, latched) ← robot_manager
//   /robot/start_stack, stop_stack, reload_stack, set_model (services) → robot_manager
//   /robot_description  (std_msgs/String, latched)            ← robot_state_publisher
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
  warnings: string[];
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
  /** the uploaded package the URDF is from ('' : smabo's own model) */
  package: string;
  /** how the URDF's mobile robot holds its motors ('none': it has no wheels) */
  mount: string;
  robots: RobotModel[];
  stacks: Record<Stack, StackState>;
  /** changing the URDF */
  busy: boolean;
  message: string;
  /** the last command failed, or the model could not be read */
  error: string;
}

/** smabo_interfaces/msg/RobotState, as rosbridge sends it */
export interface RobotStateMsg extends Omit<RobotState, 'robots' | 'stacks'> {
  robots: { name: string; source: string; nav: boolean; plan: boolean }[];
  nav: StackState;
  plan: StackState;
}

export function fromMsg({ robots, nav, plan, ...rest }: RobotStateMsg): RobotState {
  return {
    ...rest,
    robots: robots.map(r => ({ name: r.name, source: r.source, stacks: { nav: r.nav, plan: r.plan } })),
    stacks: { nav, plan },
  };
}

/** robot_manager's state, or null before it has said anything (or when not connected). */
export function useRobotState(rosStatus: ConnStatus): RobotState | null {
  const [state, setState] = useState<RobotState | null>(null);
  useEffect(() => {
    if (rosStatus !== 'connected') { setState(null); return; }
    return rosClient.subscribe<RobotStateMsg>('/robot/state', 'smabo_interfaces/msg/RobotState', m => setState(fromMsg(m)));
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
  | { op: 'start_stack' | 'stop_stack'; stack: Stack }        // start / stop this stack (not the other)
  | { op: 'reload_stack'; stack: Stack }                      // read its model's files again (restarts it)
  | { op: 'set_model'; stack: Stack; robot: string };         // the model this stack uses

/** Why smabo-ros could not be asked ('' : it answered; what it could not do is in its state's `error`). */
export async function sendRobotCommand({ op, ...req }: RobotCommand): Promise<string> {
  const type = op === 'set_model' ? 'SetRobotModel' : 'StackCommand';
  try {
    await rosClient.callService(`/robot/${op}`, `smabo_interfaces/srv/${type}`, req, 30000);
    return '';
  } catch (e) {
    return (e as Error).message;
  }
}
