// Where this page's rosbridge is: the PC that served the page (ui_server runs
// next to rosbridge), on rosbridge's port. `?rosbridge=host:port` overrides it
// (e.g. `npm run dev` on another machine).
export const ROSBRIDGE_PORT = 9090;

export function rosHost(loc: { hostname: string; search: string } = window.location): string {
  const q = new URLSearchParams(loc.search).get('rosbridge');
  if (q) return q.includes(':') ? q : `${q}:${ROSBRIDGE_PORT}`;
  const h = loc.hostname.includes(':') ? `[${loc.hostname}]` : loc.hostname;
  return `${h || 'localhost'}:${ROSBRIDGE_PORT}`;
}
