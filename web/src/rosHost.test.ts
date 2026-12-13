import { describe, expect, it } from 'vitest';
import { rosHost } from './rosHost';

describe('rosHost', () => {
  it('is the page\'s host on rosbridge\'s port', () => {
    expect(rosHost({ hostname: '192.168.1.10', search: '' })).toBe('192.168.1.10:9090');
    expect(rosHost({ hostname: '::1', search: '' })).toBe('[::1]:9090');
  });
  it('?rosbridge= overrides it', () => {
    expect(rosHost({ hostname: 'localhost', search: '?rosbridge=10.0.0.2:9095' })).toBe('10.0.0.2:9095');
    expect(rosHost({ hostname: 'localhost', search: '?rosbridge=10.0.0.2' })).toBe('10.0.0.2:9090');
  });
});
