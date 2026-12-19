import { describe, expect, it } from 'vitest';
import { srdfFits, type SrdfModel, type UrdfModel } from './robotModel';

const urdf = { links: new Map([['base', []], ['tool', []]]), joints: [{ name: 'j1' }, { name: 'grip' }] } as unknown as UrdfModel;
const sem = (...groups: SrdfModel['groups']): SrdfModel => ({ groups, states: [] });

describe('srdfFits', () => {
  it('is true for this robot\'s groups', () => {
    expect(srdfFits(sem({ name: 'arm', joints: ['j1'], tip: 'tool' }, { name: 'hand', joints: ['grip'] }), urdf)).toBe(true);
  });
  it('is false for the groups of the model before', () => {
    expect(srdfFits(sem({ name: 'arm', joints: [], tip: 'arm_tool0' }), urdf)).toBe(false);
    expect(srdfFits(sem({ name: 'gripper', joints: ['left_hand'] }), urdf)).toBe(false);
  });
});
