#!/usr/bin/env python3
"""mission_cli - operator console for the autonomous mapping mission (runs on the laptop).

Interactive:   ros2 run autonomous_mapper mission_cli
One-shot:      ros2 run autonomous_mapper mission_cli start room --return
               ros2 run autonomous_mapper mission_cli fetch <map_name>

The console prints every status change.  When exploration ends it asks you to
inspect the map in RViz and to approve it, asks for a map name, has the Jetson
save the map and then copies it to the laptop with checksum verification.
"""
import hashlib
import os
import socket
import sys
import threading
import time
import urllib.request

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from autonomous_mapper_interfaces.action import ExploreMap
from autonomous_mapper_interfaces.msg import MissionStatus
from autonomous_mapper_interfaces.srv import (ConfirmTransfer, GetMapChunk, ListMapFiles, ReviewMap,
                                              SaveNamedMap)

NS = '/autonomous_mapper/'
HELP = """Commands:
  start [global|room] [--return] [--no-spin] [--max <seconds>]   start a mapping mission
  pause | resume | stop            control a running mission (stop keeps the map for review)
  status                           print the full status
  approve                          accept the map shown in RViz (then you are asked for a name)
  reject                           reject the map and continue exploring
  cancel                           reject the map and end the mission without saving
  save <name>                      save the approved map under <name>
  fetch <name>                     copy a saved map from the Jetson to this laptop
  maps                             list maps saved on the Jetson
  skip                             finish without copying the map to the laptop
  help | quit
"""


class Cli(Node):

    def __init__(self):
        super().__init__('mission_cli', namespace='autonomous_mapper')
        self.maps_root = self.declare_parameter(
            'maps_root', '/root/rocky_final/maps').value
        self.status = None
        self._last = (None, None, None)
        self.prompted = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionStatus, NS + 'status', self.on_status, latched)
        self.explore = ActionClient(self, ExploreMap, NS + 'explore')
        self.trig = {n: self.create_client(Trigger, NS + n)
                     for n in ('pause', 'resume', 'stop', 'skip_transfer')}
        self.review = self.create_client(ReviewMap, NS + 'review_map')
        self.save = self.create_client(SaveNamedMap, NS + 'save_map')
        self.list_files = self.create_client(ListMapFiles, NS + 'list_map_files')
        self.get_chunk = self.create_client(GetMapChunk, NS + 'get_map_chunk')
        self.confirm = self.create_client(ConfirmTransfer, NS + 'confirm_transfer')

    # ---------------------------------------------------------------- status
    def on_status(self, s):
        self.status = s
        key = (s.state, s.last_event, s.sub_state if s.state in ('PREFLIGHT', 'PAUSED') else '')
        if key != self._last:
            if s.last_event and s.last_event != self._last[1]:
                print('\r[%7.1fs] %-22s %s' % (s.elapsed_s, s.state, s.last_event))
            elif s.state != self._last[0] or key[2] != self._last[2]:
                print('\r[%7.1fs] %-22s %s' % (s.elapsed_s, s.state, key[2]))
            self._last = key
        if s.state != self.prompted:
            if s.state == 'AWAITING_REVIEW':
                self.prompted = s.state
                self.print_report(s)
                print('\n>>> Inspect the map in RViz. Type "approve", "reject" (keep exploring) or "cancel".')
            elif s.state == 'AWAITING_FILENAME':
                self.prompted = s.state
                print('\n>>> Map approved. Type "save <name>" to store it (letters, digits, _ and -).')
            elif s.state in ('EXPLORING', 'IDLE'):
                self.prompted = None
        sys.stdout.flush()

    def print_report(self, s):
        print('\n================ EXPLORATION REPORT ================')
        print(' outcome            : %s' % (s.outcome or '-'))
        print(' reason             : %s' % (s.outcome_reason or '-'))
        print(' mode               : %s' % s.mode)
        print(' duration           : %.0f s' % s.elapsed_s)
        print(' mapped free area   : %.1f m2' % s.explored_area_m2)
        print(' outline closed     : %.0f %%' % (100 * s.boundary_closure))
        print(' distance travelled : %.1f m' % s.distance_travelled_m)
        print(' goals              : %d sent, %d succeeded, %d failed' % (
            s.goals_sent, s.goals_succeeded, s.goals_failed))
        print(' frontiers left     : %d blocked, %d unreachable' % (
            s.frontiers_blacklisted, s.frontiers_unreachable))
        print(' return to start    : %s' % s.return_status)
        if s.rooms:
            print(' rooms:')
            for r in s.rooms:
                print('   R%-3d %-20s %6.1f m2  coverage %3.0f %%  attempts %d' % (
                    r.id, r.state, r.area_m2, 100 * r.coverage, r.attempts))
        print('====================================================')

    # ---------------------------------------------------------------- calls
    def call(self, client, req, timeout=10.0):
        # discovery across the network can take several seconds right after the console starts
        if not client.wait_for_service(timeout_sec=10.0):
            print('  ! service %s is not available (is the mapping stack running on the Jetson?)'
                  % client.srv_name)
            return None
        fut = client.call_async(req)
        t_end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.02)
        if not fut.done():
            print('  ! no answer from %s' % client.srv_name)
            return None
        return fut.result()

    def cmd_start(self, args):
        goal = ExploreMap.Goal()
        goal.mode = ExploreMap.Goal.MODE_ROOM if 'room' in args else ExploreMap.Goal.MODE_GLOBAL
        goal.return_to_start = '--return' in args
        goal.initial_spin = '--no-spin' not in args
        if '--max' in args:
            goal.max_duration_s = float(args[args.index('--max') + 1])
        if not self.explore.wait_for_server(timeout_sec=5.0):
            print('  ! the exploration server is not available on the Jetson')
            return
        fut = self.explore.send_goal_async(goal)
        t_end = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.05)
        if not fut.done() or not fut.result().accepted:
            print('  ! start rejected (a mission is already active)')
            return
        print('  mission started: mode=%s return_to_start=%s' % (
            'room' if goal.mode else 'global', goal.return_to_start))

    def cmd_trigger(self, name):
        r = self.call(self.trig[name], Trigger.Request())
        if r is not None:
            print('  %s: %s' % ('ok' if r.success else 'refused', r.message))

    def cmd_review(self, decision):
        r = self.call(self.review, ReviewMap.Request(decision=decision), 20.0)
        if r is not None:
            print('  %s' % r.message)

    def cmd_save(self, name):
        req = SaveNamedMap.Request()
        req.name, req.save_pose_graph = name, True
        print('  saving "%s" on the Jetson ...' % name)
        r = self.call(self.save, req, 90.0)
        if r is None:
            return
        if not r.success:
            print('  ! not saved: %s' % r.message)
            if r.suggested_name:
                print('    a free name would be: %s' % r.suggested_name)
            if r.error == SaveNamedMap.Response.WRONG_STATE:
                print('>>> Review the map first: type "approve", "reject" or "cancel".')
            elif r.error in (SaveNamedMap.Response.NAME_INVALID, SaveNamedMap.Response.NAME_EXISTS):
                print('>>> Type "save <another_name>".')
            else:
                print('>>> Saving failed; try "save <name>" again.')
            return
        print('  saved on the Jetson: %s  (%s)' % (r.directory, ', '.join(r.files)))
        self.cmd_fetch(name)

    def cmd_maps(self):
        r = self.call(self.list_files, ListMapFiles.Request())
        if r is not None:
            print('  maps on the Jetson: %s' % (', '.join(r.names) or '(none)'))
        if os.path.isdir(self.maps_root):
            local = sorted(n for n in os.listdir(self.maps_root) if not n.startswith('.'))
            print('  maps on the laptop: %s' % (', '.join(local) or '(none)'))

    def cmd_fetch(self, name):
        """Pull a map from the Jetson, verify checksums, never overwrite."""
        lst = self.call(self.list_files, ListMapFiles.Request(name=name), 30.0)
        if lst is None or not lst.success:
            print('  ! cannot fetch: %s' % (lst.message if lst else 'no answer'))
            return False
        final = os.path.join(self.maps_root, name)
        if os.path.exists(final):
            same = all(os.path.isfile(os.path.join(final, f)) and file_sha(os.path.join(final, f)) == h
                       for f, h in zip(lst.names, lst.sha256))
            if same:
                print('  the laptop already has an identical copy in %s' % final)
                self.call(self.confirm, ConfirmTransfer.Request(name=name, files=lst.names,
                                                                sha256=lst.sha256))
                return True
            print('  ! %s already exists on the laptop with different content; it is NOT overwritten.'
                  % final)
            print('    Move it away or type "skip" to finish without a laptop copy.')
            return False
        partial = os.path.join(self.maps_root, '.%s.partial.%d' % (name, os.getpid()))
        os.makedirs(partial)
        t0, total = time.monotonic(), 0
        base = self._reachable_url(lst.http_urls)
        print('  copying over %s' % (base or 'the ROS chunk service (HTTP not reachable)'))
        for f, size, digest in zip(lst.names, lst.sizes, lst.sha256):
            if base:
                ok, h = self._download_http(base + f, size, os.path.join(partial, f))
                if not ok:
                    print('  HTTP copy of %s failed; falling back to the chunk service' % f)
                    ok, h = self._download(name, f, size, os.path.join(partial, f))
            else:
                ok, h = self._download(name, f, size, os.path.join(partial, f))
            if not ok:
                print('  ! transfer of %s failed; partial download left in %s' % (f, partial))
                return False
            if h != digest:
                print('  ! checksum mismatch for %s; partial download left in %s' % (f, partial))
                return False
            total += size
        dt = max(time.monotonic() - t0, 1e-3)
        print('  %.1f MB in %.1f s (%.1f MB/s)' % (total / 1e6, dt, total / 1e6 / dt))
        os.rename(partial, final)
        c = self.call(self.confirm, ConfirmTransfer.Request(name=name, files=lst.names,
                                                            sha256=lst.sha256), 30.0)
        print('  copied to the laptop and verified (SHA-256): %s' % final)
        for f, size in zip(lst.names, lst.sizes):
            print('     %-18s %8d bytes' % (f, size))
        if c is None or not c.success:
            print('  (the Jetson did not acknowledge the confirmation - the files are nevertheless verified)')
        return True

    CHUNK = 32768        # small chunks: a lost UDP fragment costs a retransmission of 32 KB, not 256 KB
    WINDOW = 1           # requests in flight.  More than one overruns small kernel socket buffers on the
                         # Jetson and replies get lost; HTTP is the fast path, this is the fallback

    @staticmethod
    def _reachable_url(urls):
        """The Jetson may offer several addresses (wired, Wi-Fi): use the one that connects fastest."""
        best, best_t = '', None
        for u in urls:
            host, port = u.split('/')[2].split(':')
            t = time.monotonic()
            try:
                socket.create_connection((host, int(port)), timeout=2.0).close()
            except OSError:
                continue
            dt = time.monotonic() - t
            if best_t is None or dt < best_t:
                best, best_t = u, dt
        return best

    @staticmethod
    def _download_http(url, size, path):
        h = hashlib.sha256()
        try:
            with urllib.request.urlopen(url, timeout=30) as r, open(path, 'wb') as fh:
                for chunk in iter(lambda: r.read(1 << 20), b''):
                    fh.write(chunk)
                    h.update(chunk)
        except (OSError, ValueError):
            return False, ''
        return os.path.getsize(path) == size, h.hexdigest()

    def _download(self, name, f, size, path):
        """Pipelined download of one file; returns (ok, sha256 hex)."""
        if not self.get_chunk.wait_for_service(timeout_sec=10.0):
            return False, ''
        offsets = list(range(0, size, self.CHUNK)) or [0]
        pending, done, nxt, h, written = {}, {}, 0, hashlib.sha256(), 0
        tries = {}
        with open(path, 'wb') as fh:
            while written < len(offsets):
                while nxt < len(offsets) and len(pending) < self.WINDOW:
                    off = offsets[nxt]
                    req = GetMapChunk.Request(name=name, file=f, offset=off, max_bytes=self.CHUNK)
                    pending[off] = (self.get_chunk.call_async(req), time.monotonic())
                    nxt += 1
                for off, (fut, t) in list(pending.items()):
                    if fut.done():
                        r = fut.result()
                        del pending[off]
                        if r is None or not r.success:
                            return False, ''
                        done[off] = bytes(r.data)
                    elif time.monotonic() - t > 5.0:               # lost request/reply: send it again
                        tries[off] = tries.get(off, 0) + 1
                        if tries[off] > 6:
                            return False, ''
                        req = GetMapChunk.Request(name=name, file=f, offset=off, max_bytes=self.CHUNK)
                        pending[off] = (self.get_chunk.call_async(req), time.monotonic())
                while written < len(offsets) and offsets[written] in done:   # write strictly in order
                    data = done.pop(offsets[written])
                    fh.write(data)
                    h.update(data)
                    written += 1
                time.sleep(0.002)
        return os.path.getsize(path) == size, h.hexdigest()

    def run_command(self, line):
        parts = line if isinstance(line, list) else line.strip().split()
        if not parts:
            return True
        cmd, args = parts[0].lower(), parts[1:]
        if cmd in ('quit', 'exit', 'q'):
            return False
        if cmd == 'help':
            print(HELP)
        elif cmd == 'start':
            self.cmd_start(args)
        elif cmd in ('pause', 'resume', 'stop'):
            self.cmd_trigger(cmd)
        elif cmd == 'skip':
            self.cmd_trigger('skip_transfer')
        elif cmd == 'approve':
            self.cmd_review(ReviewMap.Request.APPROVE)
        elif cmd == 'reject':
            self.cmd_review(ReviewMap.Request.RESUME)
        elif cmd == 'cancel':
            self.cmd_review(ReviewMap.Request.CANCEL)
        elif cmd == 'save' and args:
            self.cmd_save(' '.join(args))        # a name with spaces is rejected by the server
        elif cmd == 'fetch' and args:
            self.cmd_fetch(args[0])
        elif cmd == 'maps':
            self.cmd_maps()
        elif cmd == 'status':
            if self.status is None:
                print('  no status received yet')
            else:
                s = self.status
                print('  state %s %s | mode %s | %.0f s | %.1f m2 | closure %.0f%% | goals %d/%d ok, %d failed'
                      ' | frontiers %d open, %d blocked, %d unreachable | room %d' % (
                          s.state, s.sub_state, s.mode, s.elapsed_s, s.explored_area_m2,
                          100 * s.boundary_closure, s.goals_succeeded, s.goals_sent, s.goals_failed,
                          s.frontiers_eligible, s.frontiers_blacklisted, s.frontiers_unreachable,
                          s.current_room_id))
                if s.outcome:
                    self.print_report(s)
        else:
            print('  unknown command; type "help"')
        return True


def file_sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def main():
    rclpy.init()
    node = Cli()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    try:
        if argv:
            time.sleep(1.5)                      # discovery
            node.run_command(argv)
            time.sleep(0.5)
        else:
            print('Autonomous mapper - operator console. Type "help" for commands.')
            time.sleep(1.0)
            while rclpy.ok():
                try:
                    line = input('mapper> ')
                except EOFError:
                    break
                if not node.run_command(line):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.flush()
        os._exit(0)          # the spin thread is a daemon: leave without waiting for it


if __name__ == '__main__':
    main()
