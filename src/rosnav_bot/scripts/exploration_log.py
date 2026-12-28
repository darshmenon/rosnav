#!/usr/bin/env python3
"""Explainable exploration log (pure Python, no ROS).

Every goal pick records the candidate frontiers with their score components,
the chosen one, why the others were rejected, and later the cancel/finish
reasons. Records are plain dicts, optionally appended to a JSONL file as they
happen. CLI:  python3 exploration_log.py <file.jsonl>  prints the timeline;
--html out.html writes a self-contained HTML report.

Record shapes (all carry "type" and "t"):
  pick   goal_id, chosen, candidates[{id,point,gain,distance,score,
         hysteresis_bonus,penalty}], rejects[{id,point,reason,detail}], switch
  event  kind (cancel|finish|reached|failed|no_pick|...), goal_id, reason, ...
"""
import html as _html
import json
import sys
import time

REJECT_REASONS = (
    'failed_recently', 'blacklisted', 'suspicious', 'visited',
    'below_min_goal_info_gain', 'suppressed_area',
    'unreachable', 'costmap', 'too_near', 'beside_visited',
)

_PHRASES = {
    'failed_recently': 'was inside a failed-radius',
    'blacklisted': 'was blacklisted after repeated failures',
    'suspicious': 'was rejected as suspicious',
    'visited': 'was already visited',
    'below_min_goal_info_gain': 'had gain below min_goal_info_gain',
    'suppressed_area': 'was in a suppressed stuck area',
    'unreachable': 'was unreachable',
    'costmap': 'was blocked by the costmap',
    'too_near': 'was too near the robot',
    'beside_visited': 'was beside an already visited spot',
}


def _r(v, n=2):
    return round(float(v), n) if isinstance(v, (int, float)) else v


class ExplorationLog:
    def __init__(self, path='', max_records=20000, clock=time.time):
        self.path = path or ''
        self.records = []
        self._pending = []
        self._max = max_records
        self._clock = clock
        if self.path:
            open(self.path, 'w').close()   # fresh file per run

    # -- recording ---------------------------------------------------
    def _emit(self, rec):
        self.records.append(rec)
        if len(self.records) > self._max:
            del self.records[0]
        if self.path:
            try:
                with open(self.path, 'a') as fh:
                    fh.write(json.dumps(rec) + '\n')
            except OSError:
                pass
        return rec

    def begin_pick(self):
        """Forget rejects gathered for an abandoned pick attempt."""
        self._pending = []

    def record_reject(self, frontier_id, reason, point=None, detail=''):
        """Note why a frontier was dropped; attached to the next pick."""
        self._pending.append({
            'id': frontier_id, 'point': [_r(point[0]), _r(point[1])] if point else None,
            'reason': reason, 'detail': detail})

    def record_pick(self, goal_id, chosen, candidates, switch=None, t=None):
        """chosen: candidate id. candidates: dicts with id, point, gain,
        distance, score, hysteresis_bonus, penalty. switch: optional
        {decision: 'kept_incumbent'|'switched', margin, incumbent}."""
        cands = []
        for c in candidates:
            cands.append({
                'id': c['id'],
                'point': [_r(c['point'][0]), _r(c['point'][1])] if c.get('point') else None,
                'gain': _r(c.get('gain', 0.0)), 'distance': _r(c.get('distance', 0.0)),
                'score': _r(c.get('score', 0.0)),
                'hysteresis_bonus': _r(c.get('hysteresis_bonus', 0.0)),
                'penalty': _r(c.get('penalty', 0.0))})
        rec = {'type': 'pick', 't': self._clock() if t is None else t,
               'goal_id': goal_id, 'chosen': chosen, 'candidates': cands,
               'rejects': self._pending, 'switch': switch or {}}
        self._pending = []
        return self._emit(rec)

    def record_event(self, kind, goal_id=None, reason='', t=None, **fields):
        rec = {'type': 'event', 't': self._clock() if t is None else t,
               'kind': kind, 'goal_id': goal_id, 'reason': reason}
        rec.update(fields)
        return self._emit(rec)

    # -- output ------------------------------------------------------
    def to_jsonl(self):
        return ''.join(json.dumps(r) + '\n' for r in self.records)

    @classmethod
    def from_jsonl(cls, text):
        log = cls()
        for line in text.splitlines():
            line = line.strip()
            if line:
                log.records.append(json.loads(line))
        return log

    def summarize(self):
        picks = [r for r in self.records if r['type'] == 'pick']
        events = [r for r in self.records if r['type'] == 'event']
        rejects, kinds = {}, {}
        for p in picks:
            for rj in p['rejects']:
                rejects[rj['reason']] = rejects.get(rj['reason'], 0) + 1
        for e in events:
            kinds[e['kind']] = kinds.get(e['kind'], 0) + 1
        finish = next((e['reason'] for e in reversed(events) if e['kind'] == 'finish'), None)
        return {
            'picks': len(picks), 'events': kinds, 'rejects': rejects,
            'kept_incumbent': sum(1 for p in picks
                                  if p['switch'].get('decision') == 'kept_incumbent'),
            'finish_reason': finish}

    def _pick(self, goal_id):
        return next((r for r in self.records
                     if r['type'] == 'pick' and r['goal_id'] == goal_id), None)

    def explain(self, goal_id):
        p = self._pick(goal_id)
        if p is None:
            return f'no pick recorded for goal {goal_id}'
        by_id = {c['id']: c for c in p['candidates']}
        ch = by_id.get(p['chosen'])
        if ch is None:
            return f'goal {goal_id}: chose {p["chosen"]} (no score components recorded)'
        s = (f'chose {ch["id"]} (gain {ch["gain"]:.1f} m2, {ch["distance"]:.1f} m)')
        sw = p['switch'] or {}
        if sw.get('decision') == 'kept_incumbent':
            s += (f' by keeping the current goal because the best rival did not beat it'
                  f' by the {sw.get("margin", 0.0):.2f} switch margin')
        elif sw.get('decision') == 'switched':
            s += f' by switching away from {sw.get("incumbent", "the current goal")}'
        if ch['hysteresis_bonus']:
            s += f' with a +{ch["hysteresis_bonus"]:.1f} hysteresis bonus'
        items = []   # (id, clause)
        for rj in p['rejects'][:3]:
            ph = _PHRASES.get(rj['reason'], rj['reason'])
            if rj.get('detail'):
                ph += f' ({rj["detail"]})'
            items.append((rj['id'], f'{rj["id"]} {ph}'))
        lower = sorted((c for c in p['candidates'] if c['id'] != ch['id']),
                       key=lambda c: -c['score'])[:2]
        for c in lower:
            items.append((c['id'], f'{c["id"]} scored lower ({c["score"]:.1f} vs {ch["score"]:.1f})'))
        items = items[:3]
        if items:
            s += (' over ' + ', '.join(i for i, _ in items)
                  + ' because ' + '; '.join(c for _, c in items))
        out = next((e for e in self.records if e['type'] == 'event'
                    and e['goal_id'] == goal_id and e['kind'] != 'pick'), None)
        if out:
            s += f'; then {out["kind"]}' + (f' ({out["reason"]})' if out['reason'] else '')
        return s

    def timeline(self):
        lines = []
        t0 = self.records[0]['t'] if self.records else 0.0
        for r in self.records:
            dt = r['t'] - t0
            if r['type'] == 'pick':
                lines.append(f'[{dt:7.1f}s] goal {r["goal_id"]}: {self.explain(r["goal_id"])}')
            else:
                lines.append(f'[{dt:7.1f}s] {r["kind"]}'
                             + (f' goal {r["goal_id"]}' if r['goal_id'] is not None else '')
                             + (f': {r["reason"]}' if r['reason'] else ''))
        return '\n'.join(lines)

    # -- HTML report -------------------------------------------------
    def verdict(self):
        """Plain-language 2-4 sentence summary built only from what the log shows."""
        s = self.summarize()
        picks = s['picks']
        events = [r for r in self.records if r['type'] == 'event']
        cancels = {}
        for e in events:
            if e['kind'] == 'cancel':
                cancels[e['reason']] = cancels.get(e['reason'], 0) + 1
        rej = s['rejects']
        fin = s['finish_reason']
        if not self.records:
            return 'The log is empty: no goals were picked and nothing was recorded.'
        out = [f'The explorer picked {picks} goal(s).']
        if cancels:
            out.append('Cancels: ' + ', '.join(f'{n} {k}' for k, n in sorted(cancels.items())) + '.')
        if fin is None:
            out.append('No finish was recorded, so the run may still be going or was stopped early.')
            return ' '.join(out)
        n_fail = rej.get('failed_recently', 0) + rej.get('blacklisted', 0) + rej.get('suppressed_area', 0)
        if fin == 'no_frontiers':
            out.append('It ended because no frontiers were left to explore.')
            out.append('Next: nothing to fix if the map looks complete; otherwise check that the map has '
                       'open edges the robot can see.')
        elif fin == 'plateau':
            out.append('It ended because the map stopped growing (plateau).')
            out.append('Next: if coverage is low, lower the plateau limit or check for a stuck robot.')
        elif fin == 'all_suppressed':
            out.append(f'It ended because every remaining frontier was suppressed ({n_fail} rejected by '
                       f'failures or stuck areas, {rej.get("suspicious", 0)} as suspicious), not because '
                       'the map was done.')
            out.append('Next: raise failed_frontier_min_radius or retry after clearing the costmap.')
        elif fin == 'robot_fallen':
            out.append(f'It ended because the robot stayed fallen ({cancels.get("fall", 0)} goal(s) '
                       'cancelled by the fall signal).')
            out.append('Next: the fall signal stayed True, check the walker.')
        else:
            out.append(f'It ended with reason "{fin}".')
        return ' '.join(out)

    def to_html(self):
        e = lambda v: _html.escape(str(v), quote=True)  # noqa: E731
        s = self.summarize()
        picks = [r for r in self.records if r['type'] == 'pick']
        events = [r for r in self.records if r['type'] == 'event']
        t0 = self.records[0]['t'] if self.records else 0.0
        h = ['<!doctype html><html lang="en"><head><meta charset="utf-8">',
             '<meta name="viewport" content="width=device-width,initial-scale=1">',
             '<title>Exploration report</title><style>',
             'body{font:14px/1.45 system-ui,sans-serif;margin:1.5em;max-width:1100px;color:#222}',
             'table{border-collapse:collapse;width:100%;margin:.6em 0 1.4em}',
             'th,td{border:1px solid #ccc;padding:.3em .5em;text-align:left;vertical-align:top}',
             'th{background:#f2f2f2}.v{background:#eef5ff;border-left:4px solid #3b82f6;padding:.6em 1em}',
             '.chosen{font-weight:bold}small{color:#666}</style></head><body>',
             '<h1>Exploration report</h1>',
             f'<p class="v">{e(self.verdict())}</p>',
             f'<p>Picks: {s["picks"]} &middot; kept incumbent: {s["kept_incumbent"]} &middot; '
             f'finish reason: <b>{e(s["finish_reason"] or "none recorded")}</b></p>',
             '<h2>Picks</h2>']
        if picks:
            h.append('<table><tr><th>goal</th><th>t (s)</th><th>candidates (gain / dist / score / '
                     'hysteresis / penalty)</th><th>chosen</th><th>explanation</th></tr>')
            for p in picks:
                cl = []
                for c in p['candidates']:
                    cls = ' class="chosen"' if c['id'] == p['chosen'] else ''
                    cl.append(f'<div{cls}>{e(c["id"])}: {e(c["gain"])} / {e(c["distance"])} / '
                              f'{e(c["score"])} / {e(c["hysteresis_bonus"])} / {e(c["penalty"])}</div>')
                h.append(f'<tr><td>{e(p["goal_id"])}</td><td>{p["t"] - t0:.1f}</td>'
                         f'<td>{"".join(cl) or "<small>none</small>"}</td><td>{e(p["chosen"])}</td>'
                         f'<td>{e(self.explain(p["goal_id"]))}</td></tr>')
            h.append('</table>')
        else:
            h.append('<p><small>No picks recorded.</small></p>')
        h.append('<h2>Rejects by reason</h2>')
        groups = {}
        for p in picks:
            for rj in p['rejects']:
                groups.setdefault(rj['reason'], []).append((p['goal_id'], rj))
        if groups:
            h.append('<table><tr><th>reason</th><th>count</th><th>examples (goal: frontier, note)</th></tr>')
            for reason, items in sorted(groups.items(), key=lambda kv: -len(kv[1])):
                ex = '<br>'.join(f'{e(g)}: {e(rj["id"])}' + (f', {e(rj["detail"])}' if rj.get('detail') else '')
                                 for g, rj in items[:10])
                if len(items) > 10:
                    ex += f'<br><small>... {len(items) - 10} more</small>'
                h.append(f'<tr><td>{e(reason)}</td><td>{len(items)}</td><td>{ex}</td></tr>')
            h.append('</table>')
        else:
            h.append('<p><small>No rejects recorded.</small></p>')
        h.append('<h2>Events</h2>')
        if events:
            h.append('<table><tr><th>t (s)</th><th>kind</th><th>goal</th><th>reason</th><th>detail</th></tr>')
            for ev in events:
                h.append(f'<tr><td>{ev["t"] - t0:.1f}</td><td>{e(ev["kind"])}</td>'
                         f'<td>{e("" if ev["goal_id"] is None else ev["goal_id"])}</td>'
                         f'<td>{e(ev["reason"])}</td><td>{e(ev.get("detail", ""))}</td></tr>')
            h.append('</table>')
        else:
            h.append('<p><small>No events recorded.</small></p>')
        h.append('</body></html>')
        return '\n'.join(h)

    def write_html(self, path):
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(self.to_html())


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    html_out = None
    if '--html' in argv:
        i = argv.index('--html')
        if i + 1 >= len(argv):
            print('usage: exploration_log.py <file.jsonl> [--html out.html]')
            return 2
        html_out = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    if len(argv) != 1:
        print('usage: exploration_log.py <file.jsonl> [--html out.html]')
        return 2
    with open(argv[0]) as fh:
        log = ExplorationLog.from_jsonl(fh.read())
    if html_out:
        log.write_html(html_out)
        print(f'wrote {html_out}')
        return 0
    print(log.timeline())
    print('summary:', json.dumps(log.summarize()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
