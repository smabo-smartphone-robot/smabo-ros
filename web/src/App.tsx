// smabo-ros's own control screen: Navigation (Nav2, SLAM) and Motion Plan (MoveIt2).
// ui_server serves it from the PC that runs smabo-ros, and the page talks only
// to that PC's rosbridge. Open it at http://<that PC's address>:9091/.
import { useEffect } from 'react';
import { Nav } from './tabs/Nav';
import { Plan } from './tabs/Plan';
import { rosClient } from './ros/ros';
import { rosHost } from './rosHost';
import { tr, useLang, type LangPref } from './i18n';
import { usePersistentState } from './hooks/usePersistentState';

const TABS = [
  { id: 'nav', label: 'Navigation', component: Nav },
  { id: 'plan', label: 'Motion Plan', component: Plan },
] as const;
type TabId = typeof TABS[number]['id'];
const isTabId = (v: unknown): v is TabId => TABS.some(t => t.id === v);

export default function App() {
  useLang(s => s.lang);   // re-render everything when the language changes
  const pref = useLang(s => s.pref);
  const setPref = useLang(s => s.setPref);
  const [tab, setTab] = usePersistentState<TabId>('smabo-ros-ui:tab', 'nav', isTabId);
  const host = rosHost();

  // this page exists to drive this PC's smabo-ros: connect right away
  useEffect(() => { rosClient.open(host); }, [host]);

  const Current = TABS.find(t => t.id === tab)!.component;
  return (
    <>
      <header className="ros-ui-header">
        <h1>smabo-ros</h1>
        <nav role="tablist" aria-label={tr('screen')}>
          {TABS.map(t => (
            <button key={t.id} role="tab" aria-selected={tab === t.id}
              className={tab === t.id ? 'active' : ''} onClick={() => setTab(t.id)}>{tr(t.label)}</button>
          ))}
        </nav>
        <span className="ros-ui-host" title={tr('rosbridge of this PC')}>{host}</span>
        <select value={pref} onChange={e => setPref(e.target.value as LangPref)} aria-label={tr('Language')}>
          <option value="auto">{tr('Auto (browser language)')}</option>
          <option value="en">English</option>
          <option value="ja">日本語</option>
        </select>
      </header>
      {/* the same panel box as a smabo-web pane, so the views fill the window */}
      <main className="tab-panels"><div className="tab-panel active" role="tabpanel"><Current /></div></main>
    </>
  );
}
