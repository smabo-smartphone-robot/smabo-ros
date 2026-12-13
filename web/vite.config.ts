import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';

/** roslib 1.4 starts with `var ROSLIB = this.ROSLIB || {…}`. The production
 *  build turns that top-level `this` into a not-yet-defined module object,
 *  so the built page stopped at "Cannot read properties of undefined (reading
 *  'ROSLIB')" (the dev server was fine). Nothing sets this.ROSLIB for us, so
 *  drop the lookup. */
function roslibThisFix(): Plugin {
  return {
    name: 'roslib-this-fix',
    transform(code, id) {
      if (!id.replace(/\\/g, '/').endsWith('roslib/src/RosLib.js')) return null;
      return code.replace('var ROSLIB = this.ROSLIB || {', 'var ROSLIB = {');
    },
  };
}

export default defineConfig({
  plugins: [react(), roslibThisFix()],
  base: './',
});
