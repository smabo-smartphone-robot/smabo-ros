import { rosClient } from './ros';

const EVERY_MS = 100;
const GIVE_UP_MS = 5000;

/**
 * Stop the trajectory MoveIt is running, the way RViz's Stop button does. MoveIt 2 accepts a
 * cancel of /execute_trajectory but carries on to the end (moveit2 issue 2808).
 *
 * Sends it again and again until the returned function is called (the goal has ended): a stop
 * that arrives just before the trajectory starts is lost. Without an end, gives up after a while.
 */
export function stopExecution(onGiveUp: () => void): () => void {
  const send = () => rosClient.publish('/trajectory_execution_event', { data: 'stop' });
  send();
  const again = setInterval(send, EVERY_MS);
  const end = () => { clearInterval(again); clearTimeout(limit); };
  const limit = setTimeout(() => { end(); onGiveUp(); }, GIVE_UP_MS);
  return end;
}
