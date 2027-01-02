"""Separate per-process JSONL; times are host wall-clock nanoseconds."""
import json
import sys,os

_stream = None
_failed = False

def trace(event, *fields):
    global _stream, _failed
    if _failed or not os.path.isfile('/out/.timing'):
        return
    try:
        if _stream is None:
            side = 'worker' if event == 'read' else 'view'
            _stream = open('/out/exchange_' + side + '.jsonl', 'a', buffering=1)
        _stream.write(json.dumps([event, *fields], separators=(',', ':')) + '\n')
    except OSError as exc:
        _failed = True
        print('时序记录失败:', exc, file=sys.stderr, flush=True)
