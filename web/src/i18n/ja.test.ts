// Every UI text (tr('...') in src/, and the tab names) has Japanese or is
// listed in KEEP; placeholders match; the setting resolves as expected.
import { describe, expect, it } from 'vitest';
import * as fs from 'node:fs';
import * as path from 'node:path';
import ts from 'typescript';
import { ja, KEEP } from './ja';
import { resolveLang, tr, useLang } from './index';

const SRC = path.resolve(__dirname, '..');

function keysInSrc(): Set<string> {
  const out = new Set<string>();
  const tabs = fs.readFileSync(path.join(SRC, 'App.tsx'), 'utf8');
  for (const m of tabs.matchAll(/label: '([^']+)'/g)) out.add(m[1]);
  const walk = (dir: string) => {
    for (const e of fs.readdirSync(dir, { withFileTypes: true })) {
      const p = path.join(dir, e.name);
      if (e.isDirectory()) { walk(p); continue; }
      if (!/\.tsx?$/.test(e.name) || /\.test\.tsx?$/.test(e.name) || p.includes(`${path.sep}i18n${path.sep}`)) continue;
      const sf = ts.createSourceFile(p, fs.readFileSync(p, 'utf8'), ts.ScriptTarget.Latest, true,
        p.endsWith('x') ? ts.ScriptKind.TSX : ts.ScriptKind.TS);
      const visit = (n: ts.Node) => {
        if (ts.isCallExpression(n) && n.expression.getText(sf) === 'tr' && n.arguments[0] && ts.isStringLiteralLike(n.arguments[0])) {
          out.add(n.arguments[0].text);
        }
        ts.forEachChild(n, visit);
      };
      visit(sf);
    }
  };
  walk(SRC);
  return out;
}

const hasJapanese = (s: string) => /[぀-ヿ一-鿿]/.test(s);

describe('i18n', () => {
  it('every UI text is translated or kept', () => {
    const missing = [...keysInSrc()].filter(k => !(k in ja) && !KEEP.has(k) && !hasJapanese(k));
    expect(missing).toEqual([]);
  });

  it('placeholders match', () => {
    const ph = (s: string) => [...s.matchAll(/\{(\w+)\}/g)].map(m => m[1]).sort();
    for (const [k, v] of Object.entries(ja)) expect(ph(v), k).toEqual(ph(k));
  });

  it('auto follows the browser; English is the fallback', () => {
    expect(resolveLang('auto', 'ja-JP')).toBe('ja');
    expect(resolveLang('auto', 'en-US')).toBe('en');
    expect(resolveLang('en', 'ja')).toBe('en');
    useLang.getState().setPref('ja');
    expect(tr('Navigation')).toBe('ナビゲーション');
    expect(tr('not in the table')).toBe('not in the table');
    useLang.getState().setPref('en');
    expect(tr('Navigation')).toBe('Navigation');
  });
});
