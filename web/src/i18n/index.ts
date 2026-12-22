// UI language (English / Japanese).
//
// The English text is the key: `tr('Connect')`. ja.ts translates it, and a
// text missing there stays English. `{name}` in a text is filled from args:
// `tr('Server on :{port}', { port })`.
//
// The setting ('auto' follows the browser) is remembered in localStorage.
// App subscribes to `useLang`, so a change re-renders the whole page.
import { create } from 'zustand';
import { ja } from './ja';

export type LangPref = 'auto' | 'en' | 'ja';
export type Lang = 'en' | 'ja';

const KEY = 'smabo-ros-ui.lang';

function loadPref(): LangPref {
  try {
    const v = localStorage.getItem(KEY);
    if (v === 'en' || v === 'ja' || v === 'auto') return v;
  } catch { /* storage unavailable */ }
  return 'auto';
}

/** The language a setting means; `browser` is navigator.language. */
export function resolveLang(pref: LangPref, browser?: string): Lang {
  if (pref !== 'auto') return pref;
  const b = browser ?? (typeof navigator !== 'undefined' ? navigator.language : 'en');
  return b.toLowerCase().startsWith('ja') ? 'ja' : 'en';
}

interface LangState {
  pref: LangPref;
  lang: Lang;
  setPref: (p: LangPref) => void;
}

export const useLang = create<LangState>((set) => {
  const pref = loadPref();
  const lang = resolveLang(pref);
  if (typeof document !== 'undefined') document.documentElement.lang = lang;
  return {
    pref,
    lang,
    setPref: (p) => {
      try { localStorage.setItem(KEY, p); } catch { /* storage unavailable */ }
      const l = resolveLang(p);
      if (typeof document !== 'undefined') document.documentElement.lang = l;
      set({ pref: p, lang: l });
    },
  };
});

/** `en` in the current language, with `{name}` filled from `args`. */
export function tr(en: string, args?: Record<string, string | number>): string {
  let s = useLang.getState().lang === 'ja' ? (ja[en] ?? en) : en;
  if (args) for (const [k, v] of Object.entries(args)) s = s.split(`{${k}}`).join(String(v));
  return s;
}
