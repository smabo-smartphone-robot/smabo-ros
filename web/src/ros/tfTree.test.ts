import { describe, it, expect } from 'vitest';
import * as THREE from 'three';
import { TfTree, type TransformStamped } from './tfTree';
import { mapPixels, scanPoints, costColor, yawOf } from './navScene';
import { parseRobotState, type RobotState } from './useRosState';
import { stackSummary } from '../components/StackBar';

const tf = (parent: string, child: string, x: number, y: number, yaw = 0): TransformStamped => ({
  header: { frame_id: parent },
  child_frame_id: child,
  transform: {
    translation: { x, y, z: 0 },
    rotation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) },
  },
});

const pos = (m: THREE.Matrix4 | null) => new THREE.Vector3().setFromMatrixPosition(m!);

describe('TfTree', () => {
  it('chains map → odom → base_link → laser', () => {
    const t = new TfTree();
    t.add([tf('map', 'odom', 1, 0), tf('odom', 'base_link', 0, 2, Math.PI / 2), tf('/base_link', 'laser', 0.5, 0)]);
    const p = pos(t.lookup('map', 'laser'));
    expect(p.x).toBeCloseTo(1);     // the laser sits 0.5 m ahead of a base turned 90°: +y
    expect(p.y).toBeCloseTo(2.5);
  });

  it('looks up a frame from a sibling branch', () => {
    const t = new TfTree();
    t.add([tf('odom', 'base_link', 1, 0), tf('odom', 'goal', 3, 0)]);
    expect(pos(t.lookup('base_link', 'goal')).x).toBeCloseTo(2);
  });

  it('keeps only the newest transform of an edge', () => {
    const t = new TfTree();
    t.add([tf('odom', 'base_link', 1, 0)]);
    t.add([tf('odom', 'base_link', 4, 0)]);
    expect(pos(t.lookup('odom', 'base_link')).x).toBeCloseTo(4);
  });

  it('returns null for frames that are not connected', () => {
    const t = new TfTree();
    t.add([tf('odom', 'base_link', 1, 0), tf('map', 'other', 0, 0)]);
    expect(t.lookup('map', 'base_link')).toBeNull();
    expect(t.lookup('map', 'nowhere')).toBeNull();
    expect(t.has('map')).toBe(true);
    expect(t.has('nowhere')).toBe(false);
  });
});

describe('navScene helpers', () => {
  it('colours unknown, free and occupied cells', () => {
    const px = mapPixels([-1, 0, 100], 3);
    expect(px[3]).toBe(0);                  // unknown: clear
    expect([px[4], px[7]]).toEqual([235, 255]);
    expect([px[8], px[11]]).toEqual([25, 255]);
  });

  it('turns ranges into laser-frame points and drops invalid ones', () => {
    const p = scanPoints({
      header: { frame_id: 'laser' }, angle_min: 0, angle_increment: Math.PI / 2,
      range_min: 0.1, range_max: 5, ranges: [1, null, 0.05, 2],
    });
    expect(p.length).toBe(6);
    expect(p[0]).toBeCloseTo(1); expect(p[1]).toBeCloseTo(0);
    expect(p[3]).toBeCloseTo(0); expect(p[4]).toBeCloseTo(-2);   // 270°
  });
});

describe('costmap colours and helpers', () => {
  it('leaves free / unknown cells clear and marks lethal and inscribed cells', () => {
    expect(costColor(0)[3]).toBe(0);
    expect(costColor(-1)[3]).toBe(0);
    expect(costColor(100)).toEqual([255, 0, 255, 200]);
    expect(costColor(99)).toEqual([0, 255, 255, 190]);
    const low = costColor(10), high = costColor(90);
    expect(low[2]).toBeGreaterThan(low[0]);          // blue for low cost
    expect(high[0]).toBeGreaterThan(high[2]);        // red for high cost
  });
  it('reads yaw from a quaternion', () => {
    const h = 0.7 / 2;
    expect(yawOf({ x: 0, y: 0, z: Math.sin(h), w: Math.cos(h) })).toBeCloseTo(0.7);
  });
});

describe('robot state', () => {
  const json = (o: object) => JSON.stringify(o);
  const S = (robot: string, enabled: boolean, running: boolean, available = true, warnings: string[] = []) =>
    ({ robot, enabled, available, running, warnings });
  const st = (nav: ReturnType<typeof S>, plan: ReturnType<typeof S>, over: Partial<RobotState> = {}): RobotState => ({
    robot: 'mobile', model: {}, robots: [], stacks: { nav, plan }, busy: false, message: '', error: '', ...over,
  });
  it('parses robot_manager JSON and rejects junk', () => {
    const parsed = parseRobotState(json({ robot: 'mobile + arm', model: { mount: 'dg01d_e' },
      robots: [{ name: 'arm', source: 'arm', stacks: { nav: false, plan: true } }, { bad: 1 }],
      busy: false, message: 'start plan',
      stacks: { nav: { robot: 'mobile', enabled: true, available: true, running: true }, plan: { robot: 'arm', enabled: true, warnings: ['not ESP32 servos (servos.joints): j1', 3] } }, error: '' }));
    expect(parsed).toEqual({ robot: 'mobile + arm', model: { mount: 'dg01d_e' },
      robots: [{ name: 'arm', source: 'arm', stacks: { nav: false, plan: true } }],
      busy: false, message: 'start plan', error: '',
      stacks: { nav: S('mobile', true, true), plan: S('arm', true, false, false, ['not ESP32 servos (servos.joints): j1', '3']) } });
    expect(parseRobotState(json({ robot: 'arm', stacks: {} }))?.stacks.plan).toEqual(S('', false, false, false));
    expect(parseRobotState('nope')).toBeNull();
    expect(parseRobotState(json({ stacks: {} }))).toBeNull();
  });
  it('summarises a stack for the status bar', () => {
    expect(stackSummary('disconnected', null, 'nav').tone).toBe('off');
    expect(stackSummary('connected', null, 'nav').tone).toBe('err');
    const both = st(S('mobile', true, true), S('arm', true, false));
    expect(stackSummary('connected', both, 'nav')).toEqual({ text: 'Navigation: running', tone: 'ok' });
    expect(stackSummary('connected', both, 'plan')).toEqual({ text: 'Motion Plan: starting…', tone: 'busy' });
    expect(stackSummary('connected', st(S('mobile', true, true), S('arm', false, false)), 'plan'))
      .toEqual({ text: 'Motion Plan: stopped', tone: 'off' });
    expect(stackSummary('connected', st(S('mobile', true, true), S('arm', false, false, false)), 'plan'))
      .toEqual({ text: 'the plan container is not running (docker compose up core plan)', tone: 'err' });
    expect(stackSummary('connected', st(S('mobile', true, true), S('arm', true, false), { busy: true }), 'plan').tone).toBe('busy');
  });
});
